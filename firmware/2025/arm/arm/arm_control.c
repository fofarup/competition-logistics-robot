#include "arm_control.h"

#include <math.h>
#include <string.h>

#include "fashion_star_uart_servo.h"
#include "usart_sr_task.h"
#include "user_uart.h"

extern Usart_DataTypeDef FSUS_usart1;

/*
 * 机械臂控制说明
 * ----------------
 * 这里不再用“笛卡尔 PID + 每 13 ms 重发目标”的方式控制舵机。
 * 每个末端目标只做一次逆解，然后根据同一个 time_s 为三个舵机分别
 * 计算梯形曲线的 V/A/D，最后连续发送三条 wait=0 指令，让舵机同时开始。
 *
 * 舵机轴顺序为：ID0 大臂、ID1 小臂、ID2 底座。
 * 下面的限制是当前机构的初始保守值，不是舵机数据手册的极限；实机
 * 需要根据负载、温升和结构强度重新标定。
 */

#define ARM_PROFILE_EPS_DEG             (1.0e-4)
#define ARM_PROFILE_TIME_EPS_S          (1.0e-4)
#define ARM_PROFILE_MIN_VELOCITY_DEG_S  (1.0)
#define ARM_PROFILE_BINARY_STEPS        (32U)
#define ARM_PROFILE_MARGIN_MS           (50U)
#define ARM_PROFILE_MIN_SCALE           (1.0e-6)

typedef struct
{
    double acceleration_max_deg_s2;
    double deceleration_max_deg_s2;
    double velocity_max_deg_s;
} ArmServoLimit;

/* 数组下标对应 ID0、ID1、ID2。 */
static const ArmServoLimit arm_servo_limits[ARM_SERVO_COUNT] =
{
    {300.0, 400.0, 750.0}, /* ID0，大臂 */
    {300.0, 400.0, 750.0}, /* ID1，小臂 */
    {600.0, 800.0, 600.0}  /* ID2，底座 */
};

static RobotArm_t robot_arm =
{
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f}
};

static ArmTimedMotionProfile arm_last_profile;

static double ArmControl_ClampUnit(double value)
{
    if (value < -1.0)
    {
        return -1.0;
    }
    if (value > 1.0)
    {
        return 1.0;
    }
    return value;
}

/* 计算指定 A/D/V 下的最快梯形/三角形曲线时间。 */
static double ArmControl_ProfileTime(double distance_deg,
                                     double velocity_deg_s,
                                     double acceleration_deg_s2,
                                     double deceleration_deg_s2)
{
    double acceleration_distance;
    double deceleration_distance;
    double peak_velocity;

    if (distance_deg <= ARM_PROFILE_EPS_DEG)
    {
        return 0.0;
    }
    if ((velocity_deg_s <= 0.0) ||
        (acceleration_deg_s2 <= 0.0) ||
        (deceleration_deg_s2 <= 0.0))
    {
        return INFINITY;
    }

    acceleration_distance = (velocity_deg_s * velocity_deg_s) /
                            (2.0 * acceleration_deg_s2);
    deceleration_distance = (velocity_deg_s * velocity_deg_s) /
                            (2.0 * deceleration_deg_s2);
    if (distance_deg <=
        (acceleration_distance + deceleration_distance))
    {
        /* 小位移时是三角形曲线，峰值速度低于 Vmax。 */
        peak_velocity = sqrt(
            (2.0 * distance_deg) /
            (1.0 / acceleration_deg_s2 +
             1.0 / deceleration_deg_s2));
        return peak_velocity / acceleration_deg_s2 +
               peak_velocity / deceleration_deg_s2;
    }

    return velocity_deg_s / acceleration_deg_s2 +
           velocity_deg_s / deceleration_deg_s2 +
           (distance_deg - acceleration_distance -
            deceleration_distance) / velocity_deg_s;
}

/*
 * 根据给定总时间求一组曲线参数。
 *
 * 选择策略与 Biao_arm 昨天的方案一致：
 * 1. 先检查在 Amax/Dmax/Vmax 下能否在 time_s 内完成；
 * 2. 用一个共同缩放因子 s 同时缩小 Amax、Dmax；
 * 3. 二分找到满足时间约束的最小 s，即尽量小的加速度/减速度；
 * 4. 再由位移和总时间反解峰值速度 V；
 * 5. 把 FSUS 要求的 t_acc/t_dec 量化为毫秒，并重新计算实际 A/D/V。
 *
 * 不做 A/D 二维穷举，计算量为固定 32 次二分，适合在 STM32F1 上运行。
 */
static ArmControlStatus ArmControl_CalculateProfile(
    double distance_deg,
    float time_s,
    const ArmServoLimit *limit,
    ArmServoProfile *profile)
{
    double requested_time;
    double minimum_time;
    double cap_coefficient;
    double scale_low;
    double scale_high;
    double scale_mid;
    double scale;
    double acceleration;
    double deceleration;
    double coefficient;
    double discriminant;
    double velocity;
    double t_acc;
    double t_dec;
    double t_ramp;
    double velocity_quantized;
    double acceleration_quantized;
    double deceleration_quantized;
    double predicted_time;
    uint32_t t_acc_ms;
    uint32_t t_dec_ms;
    uint8_t iteration;

    if ((limit == NULL) || (profile == NULL) ||
        !isfinite((double)time_s) || (time_s <= 0.0f) ||
        !isfinite(distance_deg) || (distance_deg < 0.0) ||
        (limit->acceleration_max_deg_s2 <= 0.0) ||
        (limit->deceleration_max_deg_s2 <= 0.0) ||
        (limit->velocity_max_deg_s < ARM_PROFILE_MIN_VELOCITY_DEG_S))
    {
        return ARM_CONTROL_INVALID_ARGUMENT;
    }

    memset(profile, 0, sizeof(*profile));
    profile->distance_deg = (float)distance_deg;
    requested_time = (double)time_s;

    if (distance_deg <= ARM_PROFILE_EPS_DEG)
    {
        /* 零位移轴也会收到一条目标指令，但不参与运动时间。 */
        profile->velocity_deg_s = ARM_PROFILE_MIN_VELOCITY_DEG_S;
        profile->t_acc_ms = ARM_SERVO_MIN_RAMP_MS;
        profile->t_dec_ms = ARM_SERVO_MIN_RAMP_MS;
        profile->predicted_time_s = 0.0f;
        return ARM_CONTROL_OK;
    }

    minimum_time = ArmControl_ProfileTime(
        distance_deg,
        limit->velocity_max_deg_s,
        limit->acceleration_max_deg_s2,
        limit->deceleration_max_deg_s2);
    if (!isfinite(minimum_time) ||
        (requested_time < (minimum_time - ARM_PROFILE_TIME_EPS_S)))
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }

    /* 判别式为零时刚好是三角形曲线，得到理论上的最低加减速度等级。 */
    cap_coefficient = 0.5 *
        (1.0 / limit->acceleration_max_deg_s2 +
         1.0 / limit->deceleration_max_deg_s2);
    scale_low = (4.0 * cap_coefficient * distance_deg) /
                (requested_time * requested_time);
    if (scale_low < ARM_PROFILE_MIN_SCALE)
    {
        scale_low = ARM_PROFILE_MIN_SCALE;
    }
    if (scale_low > 1.0)
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }
    scale_high = 1.0;

    for (iteration = 0U; iteration < ARM_PROFILE_BINARY_STEPS; ++iteration)
    {
        double candidate_acceleration;
        double candidate_deceleration;
        double candidate_coefficient;
        double candidate_discriminant;
        double candidate_velocity;

        scale_mid = 0.5 * (scale_low + scale_high);
        candidate_acceleration =
            limit->acceleration_max_deg_s2 * scale_mid;
        candidate_deceleration =
            limit->deceleration_max_deg_s2 * scale_mid;
        candidate_coefficient = 0.5 *
            (1.0 / candidate_acceleration +
             1.0 / candidate_deceleration);
        candidate_discriminant = requested_time * requested_time -
            (4.0 * candidate_coefficient * distance_deg);

        if (candidate_discriminant < 0.0)
        {
            scale_low = scale_mid;
            continue;
        }

        candidate_velocity =
            (requested_time - sqrt(candidate_discriminant)) /
            (2.0 * candidate_coefficient);
        if ((candidate_velocity < ARM_PROFILE_MIN_VELOCITY_DEG_S) ||
            (candidate_velocity > limit->velocity_max_deg_s))
        {
            /* V 超过上限时提高 A/D 等级，降低所需峰值速度。 */
            scale_low = scale_mid;
        }
        else
        {
            scale_high = scale_mid;
        }
    }

    scale = scale_high;
    acceleration = limit->acceleration_max_deg_s2 * scale;
    deceleration = limit->deceleration_max_deg_s2 * scale;
    coefficient = 0.5 * (1.0 / acceleration + 1.0 / deceleration);
    discriminant = requested_time * requested_time -
                   (4.0 * coefficient * distance_deg);
    if (discriminant < -ARM_PROFILE_TIME_EPS_S)
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }
    if (discriminant < 0.0)
    {
        discriminant = 0.0;
    }
    velocity = (requested_time - sqrt(discriminant)) /
               (2.0 * coefficient);
    if ((velocity < ARM_PROFILE_MIN_VELOCITY_DEG_S) ||
        (velocity > (limit->velocity_max_deg_s + 1.0e-3)))
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }

    t_acc = velocity / acceleration;
    t_dec = velocity / deceleration;
    t_acc_ms = (uint32_t)floor(t_acc * 1000.0 + 0.5);
    t_dec_ms = (uint32_t)floor(t_dec * 1000.0 + 0.5);
    if (t_acc_ms < ARM_SERVO_MIN_RAMP_MS)
    {
        t_acc_ms = ARM_SERVO_MIN_RAMP_MS;
    }
    if (t_dec_ms < ARM_SERVO_MIN_RAMP_MS)
    {
        t_dec_ms = ARM_SERVO_MIN_RAMP_MS;
    }
    if ((t_acc_ms > ARM_SERVO_MAX_RAMP_MS) ||
        (t_dec_ms > ARM_SERVO_MAX_RAMP_MS))
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }

    /* 用量化后的毫秒重新反解 V，确保送给舵机的参数仍对应 time_s。 */
    t_ramp = 0.001 * (double)(t_acc_ms + t_dec_ms);
    if (requested_time > (t_ramp + ARM_PROFILE_TIME_EPS_S))
    {
        velocity_quantized = distance_deg /
            (requested_time - 0.5 * t_ramp);
        predicted_time = requested_time;
    }
    else
    {
        /* 极短动作被量化为三角形曲线，时间由两个最小斜坡决定。 */
        velocity_quantized = 2.0 * distance_deg / t_ramp;
        predicted_time = t_ramp;
    }
    acceleration_quantized = velocity_quantized /
                            (0.001 * (double)t_acc_ms);
    deceleration_quantized = velocity_quantized /
                            (0.001 * (double)t_dec_ms);
    if ((velocity_quantized < ARM_PROFILE_MIN_VELOCITY_DEG_S) ||
        (velocity_quantized > (limit->velocity_max_deg_s + 1.0e-3)) ||
        (acceleration_quantized >
         (limit->acceleration_max_deg_s2 + 1.0e-3)) ||
        (deceleration_quantized >
         (limit->deceleration_max_deg_s2 + 1.0e-3)))
    {
        return ARM_CONTROL_TIME_UNACHIEVABLE;
    }

    profile->acceleration_deg_s2 = (float)acceleration_quantized;
    profile->deceleration_deg_s2 = (float)deceleration_quantized;
    profile->velocity_deg_s = (float)velocity_quantized;
    profile->t_acc_ms = (uint16_t)t_acc_ms;
    profile->t_dec_ms = (uint16_t)t_dec_ms;
    profile->predicted_time_s = (float)predicted_time;
    return ARM_CONTROL_OK;
}

/* 计算一个笛卡尔点对应的三关节角度，结果单位为度。 */
static int ArmControl_SolveAngles(const Position_t *position,
                                  Angle_t *angle)
{
    double radial;
    double radial_safe;
    double side;
    double ratio;
    double high_angle;
    double low_angle;

    if ((position == NULL) || (angle == NULL) ||
        !isfinite((double)position->x) ||
        !isfinite((double)position->y) ||
        !isfinite((double)position->z))
    {
        return 0;
    }

    radial = sqrt((double)position->x * position->x +
                  (double)position->y * position->y);
    side = sqrt(radial * radial +
                (double)position->z * position->z);
    if (side > (2.0 * (double)ARM_LENGTH + 1.0e-3))
    {
        return 0;
    }

    radial_safe = (radial < 1.0e-6) ? 1.0e-6 : radial;
    if (side < 1.0e-6)
    {
        side = 1.0e-6;
    }
    ratio = ArmControl_ClampUnit(side /
                                  (2.0 * (double)ARM_LENGTH));
    high_angle = -2.0 * asin(ratio);

    ratio = ArmControl_ClampUnit(radial_safe / side);
    if (position->z > 0.0f)
    {
        low_angle = PI -
            (-acos(ratio) + ((PI - high_angle) * 0.5));
        high_angle = high_angle +
            (-acos(ratio) + ((PI - high_angle) * 0.5));
    }
    else
    {
        low_angle = PI -
            (acos(ratio) + ((PI - high_angle) * 0.5));
        high_angle = high_angle +
            (acos(ratio) + ((PI - high_angle) * 0.5));
    }

    angle->rot = (float)(atan2((double)position->y,
                               (double)position->x) * 180.0 / PI);
    angle->low = (float)(low_angle * 180.0 / PI);
    angle->high = (float)(high_angle * 180.0 / PI);
    return isfinite((double)angle->rot) &&
           isfinite((double)angle->low) &&
           isfinite((double)angle->high);
}

/* 关节角度转换为 FSUS 舵机目标角度，顺序为 ID0、ID1、ID2。 */
static void ArmControl_JointsToServoAngles(const Angle_t *joint,
                                           float servo_angle[ARM_SERVO_COUNT])
{
    servo_angle[0] = 90.0f - joint->low + 3.0f;
    servo_angle[1] = 90.0f - joint->high + 5.0f;
    servo_angle[2] = joint->rot + 3.0f;
}

static int ArmControl_ServoAnglesValid(
    const float servo_angle[ARM_SERVO_COUNT])
{
    uint8_t index;

    for (index = 0U; index < ARM_SERVO_COUNT; ++index)
    {
        /* FSUS_SetServoAngleByVelocity() 会钳位到此范围；这里提前拒绝，
         * 防止逆解目标被静默改成另一个位置。 */
        if (!isfinite((double)servo_angle[index]) ||
            (servo_angle[index] < -180.0f) ||
            (servo_angle[index] > 160.0f))
        {
            return 0;
        }
    }
    return 1;
}

static ArmControlStatus ArmControl_SendServoProfile(
    uint8_t servo_id,
    float target_angle,
    const ArmServoProfile *profile)
{
    FSUS_STATUS status;

    status = FSUS_SetServoAngleByVelocity(
        &FSUS_usart1,
        servo_id,
        target_angle,
        profile->velocity_deg_s,
        profile->t_acc_ms,
        profile->t_dec_ms,
        0U,
        0U);
    return (status == FSUS_STATUS_SUCCESS) ?
           ARM_CONTROL_OK : ARM_CONTROL_SERVO_ERROR;
}

/* 只负责“当前位置 -> 关节角度”，发送由 implement_xyz_timed() 统一完成。 */
int solution_1(RobotArm_t *arm)
{
    if (arm == NULL)
    {
        return 0;
    }
    return ArmControl_SolveAngles(&arm->current, &arm->angle);
}

ArmControlStatus implement_xyz_timed(float x, float y, float z,
                                     float time_s)
{
    Position_t target_position;
    Angle_t current_joint;
    Angle_t target_joint;
    float current_servo[ARM_SERVO_COUNT];
    float target_servo[ARM_SERVO_COUNT];
    uint8_t servo_id[ARM_SERVO_COUNT] =
        {ARM_SERVO_LOW_ID, ARM_SERVO_HIGH_ID, ARM_SERVO_ROT_ID};
    uint8_t index;
    uint32_t wait_ms;
    ArmControlStatus status;

    if (!isfinite((double)x) || !isfinite((double)y) ||
        !isfinite((double)z) || !isfinite((double)time_s) ||
        (time_s <= 0.0f))
    {
        return ARM_CONTROL_INVALID_ARGUMENT;
    }

    target_position.x = x;
    target_position.y = y;
    target_position.z = z;

    if (!ArmControl_SolveAngles(&robot_arm.current, &current_joint) ||
        !ArmControl_SolveAngles(&target_position, &target_joint))
    {
        return ARM_CONTROL_UNREACHABLE;
    }
    ArmControl_JointsToServoAngles(&current_joint, current_servo);
    ArmControl_JointsToServoAngles(&target_joint, target_servo);
    if (!ArmControl_ServoAnglesValid(current_servo) ||
        !ArmControl_ServoAnglesValid(target_servo))
    {
        return ARM_CONTROL_UNREACHABLE;
    }

    arm_last_profile.requested_time_s = time_s;
    for (index = 0U; index < ARM_SERVO_COUNT; ++index)
    {
        status = ArmControl_CalculateProfile(
            fabs((double)target_servo[index] -
                 (double)current_servo[index]),
            time_s,
            &arm_servo_limits[index],
            &arm_last_profile.servo[index]);
        if (status != ARM_CONTROL_OK)
        {
            return status;
        }
    }

    /* wait=0：先连续发完三台舵机的目标，避免一台 wait 阻塞后再启动下一台。 */
    for (index = 0U; index < ARM_SERVO_COUNT; ++index)
    {
        status = ArmControl_SendServoProfile(
            servo_id[index],
            target_servo[index],
            &arm_last_profile.servo[index]);
        if (status != ARM_CONTROL_OK)
        {
            return status;
        }
    }

    /* 给下一个动作留出完整的共同动作时间，再加通信/量化裕量。 */
    wait_ms = (uint32_t)(time_s * 1000.0f + 0.05f) +
              ARM_PROFILE_MARGIN_MS;
    osDelay(wait_ms);

    robot_arm.target = target_position;
    robot_arm.current = target_position;
    robot_arm.angle = target_joint;
    robot_arm.current_angle = target_joint;
    return ARM_CONTROL_OK;
}

void implement_xyz(float x, float y, float z)
{
    (void)implement_xyz_timed(x, y, z, ARM_DEFAULT_MOVE_TIME_S);
}

ArmControlStatus ArmControl_GetLastProfile(ArmTimedMotionProfile *profile)
{
    if (profile == NULL)
    {
        return ARM_CONTROL_INVALID_ARGUMENT;
    }
    *profile = arm_last_profile;
    return ARM_CONTROL_OK;
}
