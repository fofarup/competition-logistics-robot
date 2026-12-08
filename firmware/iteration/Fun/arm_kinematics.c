/*
  程序说明: 机械臂几何模型、臂长配置、正运动学、逆运动学与限位校验。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-29
*/

#include "arm_kinematics.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define ARM_PI_F                 (3.14159265358979323846f)
#define ARM_RAD_TO_DEG_F         (180.0f / ARM_PI_F)
#define ARM_DEG_TO_RAD_F         (ARM_PI_F / 180.0f)
#define ARM_NUMERIC_EPSILON_F    (1.0e-5f)
#define ARM_LIMIT_EPSILON_DEG_F  (1.0e-3f)

/*
  函数说明: 判断浮点值是否有限，拒绝 NaN 和无穷。
  调用示例: ArmIk_IsFinite(value);
  参数意义: value 为输入数值。
*/
static int ArmIk_IsFinite(float value)
{
    return isfinite(value) ? 1 : 0;
}

/*
  函数说明: 校验单个关节的上下限配置。
  调用示例: ArmIk_LimitConfigIsValid(limit);
  参数意义: limit 为限幅值或关节限位配置。
*/
static int ArmIk_LimitConfigIsValid(const ArmJointLimit *limit)
{
    if ((limit->min_enabled > 1U) || (limit->max_enabled > 1U) ||
        !ArmIk_IsFinite(limit->min_deg) ||
        !ArmIk_IsFinite(limit->max_deg))
    {
        return 0;
    }

    if ((limit->min_enabled != 0U) &&
        (limit->max_enabled != 0U) &&
        (limit->min_deg > limit->max_deg))
    {
        return 0;
    }

    return 1;
}

/*
  函数说明: 校验臂长、末端偏置和全部关节限位配置。
  调用示例: ArmIk_ConfigIsValid(config);
  参数意义: config 为对应模块的配置结构。
*/
static int ArmIk_ConfigIsValid(const ArmIkConfig *config)
{
    float bd_mm;
    if ((config == NULL) ||
        !ArmIk_IsFinite(config->oa_mm) ||
        !ArmIk_IsFinite(config->ab_mm) ||
        !ArmIk_IsFinite(config->de_mm) ||
        !ArmIk_IsFinite(config->ef_mm) ||
        !ArmIk_IsFinite(config->tool_lateral_offset_mm) ||
        (config->oa_mm <= 0.0f) ||
        (config->ab_mm <= 0.0f) ||
        (config->de_mm < 0.0f) ||
        (config->ef_mm < 0.0f))
    {
        return 0;
    }

    if (ArmIk_GetForearmGeometry(config, &bd_mm, NULL) != ARM_IK_OK) return 0;
    return ArmIk_LimitConfigIsValid(&config->alpha_limit) &&
           ArmIk_LimitConfigIsValid(&config->beta_limit) &&
           ArmIk_LimitConfigIsValid(&config->gamma_limit);
}

/*
  函数说明: 检查一个关节角是否在启用的机械限位范围内。
  调用示例: ArmIk_JointWithinLimit(value, limit);
  参数意义: value 为输入数值。
            limit 为限幅值或关节限位配置。
*/
static int ArmIk_JointWithinLimit(float value, const ArmJointLimit *limit)
{
    if ((limit->min_enabled != 0U) &&
        (value < (limit->min_deg - ARM_LIMIT_EPSILON_DEG_F)))
    {
        return 0;
    }
    if ((limit->max_enabled != 0U) &&
        (value > (limit->max_deg + ARM_LIMIT_EPSILON_DEG_F)))
    {
        return 0;
    }

    return 1;
}

/*
  函数说明: 将弧度角归一化到主值区间，避免等价角重复。
  调用示例: ArmIk_NormalizeRadians(angle);
  参数意义: angle 为待归一化的弧度角。
*/
static float ArmIk_NormalizeRadians(float angle)
{
    while (angle > ARM_PI_F)
    {
        angle -= 2.0f * ARM_PI_F;
    }
    while (angle <= -ARM_PI_F)
    {
        angle += 2.0f * ARM_PI_F;
    }
    return angle;
}

/*
  函数说明: 由 BC、CD 和 C 点内角计算 BD 及水平机械零位角，不把 C 当作独立关节。
  调用示例: ArmIk_GetForearmGeometry(config, &bd_mm, &zero_gamma_deg);
  参数意义: config 为实际尺寸；bd_mm 输出等效长度，mm；zero_gamma_deg 输出 ABD 内角，度。
            可只请求其中一项；非法尺寸、非有限值或退化结构返回错误。
*/
ArmIkStatus ArmIk_GetForearmGeometry(const ArmIkConfig *config,
                                   float *bd_mm, float *zero_gamma_deg)
{
    float corner_rad, radial_mm, height_mm, length_mm, zero_deg;
    if (config == NULL || (bd_mm == NULL && zero_gamma_deg == NULL))
        return ARM_IK_NULL_POINTER;
    if (!ArmIk_IsFinite(config->bc_mm) || !ArmIk_IsFinite(config->cd_mm) ||
        !ArmIk_IsFinite(config->bcd_angle_deg) || config->bc_mm <= 0.0f ||
        config->cd_mm <= 0.0f || config->bcd_angle_deg <= 0.0f ||
        config->bcd_angle_deg >= 180.0f) return ARM_IK_INVALID_CONFIG;
    corner_rad = config->bcd_angle_deg * ARM_DEG_TO_RAD_F;
    radial_mm = config->cd_mm - config->bc_mm * cosf(corner_rad);
    height_mm = config->bc_mm * sinf(corner_rad);
    length_mm = hypotf(radial_mm, height_mm);
    zero_deg = atan2f(height_mm, radial_mm) * ARM_RAD_TO_DEG_F;
    if (!ArmIk_IsFinite(length_mm) || !ArmIk_IsFinite(zero_deg) ||
        length_mm <= ARM_NUMERIC_EPSILON_F) return ARM_IK_INVALID_CONFIG;
    if (bd_mm != NULL) *bd_mm = length_mm;
    if (zero_gamma_deg != NULL) *zero_gamma_deg = zero_deg;
    return ARM_IK_OK;
}

/*
  函数说明: 装载实际臂长、DE 水平且 EF 向下时的 F 点偏置和关节限位。
  调用示例: ArmIk_LoadDefaultConfig(config);
  参数意义: config 为对应模块的配置结构。
*/
void ArmIk_LoadDefaultConfig(ArmIkConfig *config)
{
    if (config == NULL)
    {
        return;
    }

    memset(config, 0, sizeof(*config));
    config->oa_mm = 265.0f;
    config->ab_mm = 150.0f;
    config->bc_mm = 55.6f;
    config->cd_mm = 218.47f;
    config->bcd_angle_deg = 120.0f;
    config->de_mm = 45.0f;
    config->ef_mm = 60.00f;
    /* 末端侧向偏移，单位 mm；零位向 -X 填负数，向 +X 填正数，0 表示无侧偏。 */
    config->tool_lateral_offset_mm = -10.0f;

    /* 用户已确认底座安全范围为 -180 到 +180 度。 */
    config->alpha_limit.min_deg = -180.0f;
    config->alpha_limit.max_deg = 180.0f;
    config->alpha_limit.min_enabled = 1U;
    config->alpha_limit.max_enabled = 1U;

    /* 用户已确认大臂安全范围为 0 到 180 度。 */
    config->beta_limit.min_deg = 0.0f;
    config->beta_limit.max_deg = 180.0f;
    config->beta_limit.min_enabled = 1U;
    config->beta_limit.max_enabled = 1U;

    /* 用户确认 AB 向后水平、CD 向前水平为上电零位；沿用零位即小臂下限的约定。 */
    (void)ArmIk_GetForearmGeometry(config, NULL, &config->gamma_limit.min_deg);
    config->gamma_limit.max_deg = 180.0f;
    config->gamma_limit.min_enabled = 1U;
    config->gamma_limit.max_enabled = 1U;
}

/*
  函数说明: 检查三个几何关节角是否有限且处于机械限位内。
  调用示例: ArmIk_ValidateJoints(config, joints);
  参数意义: config 为对应模块的配置结构。
            joints 为三个几何关节角，度。
*/
ArmIkStatus ArmIk_ValidateJoints(const ArmIkConfig *config,
                                 const ArmJointAngles *joints)
{
    if ((config == NULL) || (joints == NULL))
    {
        return ARM_IK_NULL_POINTER;
    }
    if (!ArmIk_ConfigIsValid(config))
    {
        return ARM_IK_INVALID_CONFIG;
    }
    if (!ArmIk_IsFinite(joints->alpha_deg) ||
        !ArmIk_IsFinite(joints->beta_deg) ||
        !ArmIk_IsFinite(joints->gamma_deg))
    {
        return ARM_IK_NUMERIC_ERROR;
    }

    if (!ArmIk_JointWithinLimit(joints->alpha_deg,
                                &config->alpha_limit) ||
        !ArmIk_JointWithinLimit(joints->beta_deg,
                                &config->beta_limit) ||
        !ArmIk_JointWithinLimit(joints->gamma_deg,
                                &config->gamma_limit))
    {
        return ARM_IK_JOINT_LIMIT;
    }

    return ARM_IK_OK;
}

/*
  函数说明: 对给定有符号径向位置求平面两连杆逆解并校验限位。
  调用示例: ArmIk_SolveCandidate(config, signed_radial_mm, wrist_z_mm, alpha_rad, result);
  参数意义: config 为对应模块的配置结构。
            signed_radial_mm 为带分支符号的水平径向距离，mm。
            wrist_z_mm 为扣除末端偏置后的腕部高度，mm。
            alpha_rad 为底座几何角，弧度。
            result 为输出计算结果。
*/
static ArmIkStatus ArmIk_SolveCandidate(const ArmIkConfig *config,
                                        float signed_radial_mm,
                                        float wrist_z_mm,
                                        float alpha_rad,
                                        ArmJointAngles *result)
{
    float wrist_radial_mm;
    float bd_mm;
    float ad_mm;
    float min_reach_mm;
    float max_reach_mm;
    float cos_gamma;
    float cos_b1;
    float gamma;
    float b1;
    float b2;
    float beta;

    if (ArmIk_GetForearmGeometry(config, &bd_mm, NULL) != ARM_IK_OK)
        return ARM_IK_INVALID_CONFIG;
    /* 0 度姿态下 DE 水平向外，EF 竖直向下；逆解先由 F 补偿到 D。 */
    wrist_radial_mm = signed_radial_mm - config->de_mm;
    ad_mm = hypotf(wrist_radial_mm, wrist_z_mm);
    min_reach_mm = fabsf(bd_mm - config->ab_mm);
    max_reach_mm = config->ab_mm + bd_mm;

    if (ad_mm < (min_reach_mm - ARM_NUMERIC_EPSILON_F))
    {
        return ARM_IK_TARGET_TOO_CLOSE;
    }
    if (ad_mm > (max_reach_mm + ARM_NUMERIC_EPSILON_F))
    {
        return ARM_IK_TARGET_TOO_FAR;
    }
    if (ad_mm <= ARM_NUMERIC_EPSILON_F)
    {
        return ARM_IK_NUMERIC_ERROR;
    }

    cos_gamma = ((config->ab_mm * config->ab_mm) +
                 (bd_mm * bd_mm) - (ad_mm * ad_mm)) /
                (2.0f * config->ab_mm * bd_mm);
    cos_b1 = ((config->ab_mm * config->ab_mm) + (ad_mm * ad_mm) -
              (bd_mm * bd_mm)) /
             (2.0f * config->ab_mm * ad_mm);

    if (cos_gamma > 1.0f) cos_gamma = 1.0f;
    if (cos_gamma < -1.0f) cos_gamma = -1.0f;
    if (cos_b1 > 1.0f) cos_b1 = 1.0f;
    if (cos_b1 < -1.0f) cos_b1 = -1.0f;

    gamma = acosf(cos_gamma);
    b1 = acosf(cos_b1);
    b2 = (ARM_PI_F * 0.5f) +
         atan2f(wrist_z_mm, wrist_radial_mm);
    beta = (ARM_PI_F * 1.5f) - (b1 + b2);

    result->alpha_deg = ArmIk_NormalizeRadians(alpha_rad) * ARM_RAD_TO_DEG_F;
    result->beta_deg = beta * ARM_RAD_TO_DEG_F;
    result->gamma_deg = gamma * ARM_RAD_TO_DEG_F;

    /* 超限只返回错误，绝不修改或钳制求出的关节角。 */
    return ArmIk_ValidateJoints(config, result);
}

/*
  函数说明: 按默认正径向分支求机械臂基坐标系 XYZ 对应的三个关节角。
  调用示例: ArmIk_Solve(config, x_mm, y_mm, z_mm, result);
  参数意义: config 为对应模块的配置结构。
            x_mm 为机械臂基坐标系 X 坐标，mm。
            y_mm 为机械臂基坐标系 Y 坐标，mm。
            z_mm 为机械臂基坐标系 Z 坐标，mm。
            result 为输出计算结果。
*/
ArmIkStatus ArmIk_Solve(const ArmIkConfig *config,
                        float x_mm,
                        float y_mm,
                        float z_mm,
                        ArmJointAngles *result)
{
    return ArmIk_SolveBranch(config,
                             x_mm,
                             y_mm,
                             z_mm,
                             ARM_IK_RADIAL_POSITIVE,
                             result);
}

/*
  函数说明: 先补偿随底座旋转的末端侧偏，再按指定径向分支求逆解；不可达或超限返回错误。
  调用示例: ArmIk_SolveBranch(config, x_mm, y_mm, z_mm, branch, result);
  参数意义: config 为对应模块的配置结构。
            x_mm 为机械臂基坐标系 X 坐标，mm。
            y_mm 为机械臂基坐标系 Y 坐标，mm。
            z_mm 为机械臂基坐标系 Z 坐标，mm。
            branch 为扣除侧偏后局部前向距离的正负分支；目标水平半径须不小于侧偏绝对值。
            result 为输出计算结果。
*/
ArmIkStatus ArmIk_SolveBranch(const ArmIkConfig *config,
                              float x_mm,
                              float y_mm,
                              float z_mm,
                              ArmIkRadialBranch branch,
                              ArmJointAngles *result)
{
    float radial_mm;
    float alpha_rad;
    double radial_squared_mm;

    if ((config == NULL) || (result == NULL))
    {
        return ARM_IK_NULL_POINTER;
    }
    if (!ArmIk_ConfigIsValid(config))
    {
        return ARM_IK_INVALID_CONFIG;
    }
    if (!ArmIk_IsFinite(x_mm) || !ArmIk_IsFinite(y_mm) ||
        !ArmIk_IsFinite(z_mm))
    {
        return ARM_IK_NUMERIC_ERROR;
    }
    if ((branch != ARM_IK_RADIAL_POSITIVE) &&
        (branch != ARM_IK_RADIAL_NEGATIVE))
    {
        return ARM_IK_INVALID_CONFIG;
    }

    /* X/Y 长度同时包含前向分量和侧偏。用 double 做平方差，减小侧偏边界处的舍入误差。 */
    radial_squared_mm = (double)x_mm * x_mm + (double)y_mm * y_mm -
        (double)config->tool_lateral_offset_mm * config->tool_lateral_offset_mm;
    if (radial_squared_mm < 0.0)
    {
        if (hypotf(x_mm, y_mm) < fabsf(config->tool_lateral_offset_mm) - ARM_NUMERIC_EPSILON_F)
            return ARM_IK_TARGET_TOO_CLOSE;
        radial_squared_mm = 0.0; /* 仅消除边界浮点舍入，实际不可达目标已拒绝。 */
    }
    radial_mm = (float)sqrt(radial_squared_mm);
    if (!ArmIk_IsFinite(radial_mm)) return ARM_IK_NUMERIC_ERROR;
    if (branch == ARM_IK_RADIAL_NEGATIVE) radial_mm = -radial_mm;
    /* 目标方位角扣除末端偏心角后，才是实际底座角；零侧偏兼容原来的两个分支。 */
    alpha_rad = ArmIk_NormalizeRadians(atan2f(x_mm, y_mm) -
        atan2f(config->tool_lateral_offset_mm, radial_mm));
    return ArmIk_SolveCandidate(config,
                                radial_mm,
                                z_mm - config->oa_mm + config->ef_mm,
                                alpha_rad,
                                result);
}

/*
  函数说明: 由三个几何关节角计算 DE 水平、EF 向下时摄像头中心 F 的 XYZ 坐标。
  调用示例: ArmIk_Forward(config, joints, result);
  参数意义: config 为对应模块的配置结构。
            joints 为三个几何关节角，度。
            result 为输出计算结果。
*/
ArmIkStatus ArmIk_Forward(const ArmIkConfig *config,
                          const ArmJointAngles *joints,
                          ArmCartesianPosition *result)
{
    ArmIkStatus joint_status;
    float bd_mm;
    float alpha;
    float beta;
    float gamma;
    float sin_alpha, cos_alpha;
    float wrist_radial_mm;
    float wrist_z_mm;
    float radial_mm;

    if ((config == NULL) || (joints == NULL) || (result == NULL))
    {
        return ARM_IK_NULL_POINTER;
    }

    joint_status = ArmIk_ValidateJoints(config, joints);
    if (joint_status != ARM_IK_OK)
    {
        return joint_status;
    }

    if (ArmIk_GetForearmGeometry(config, &bd_mm, NULL) != ARM_IK_OK)
        return ARM_IK_INVALID_CONFIG;
    alpha = joints->alpha_deg * ARM_DEG_TO_RAD_F;
    beta = joints->beta_deg * ARM_DEG_TO_RAD_F;
    gamma = joints->gamma_deg * ARM_DEG_TO_RAD_F;

    wrist_radial_mm = (-config->ab_mm * cosf(beta)) +
                      (bd_mm * cosf(gamma - beta));
    wrist_z_mm = (config->ab_mm * sinf(beta)) +
                 (bd_mm * sinf(gamma - beta));
    /* DE 提供水平向外偏移，EF 提供向下偏移；目标仍为摄像头中心 F。 */
    radial_mm = wrist_radial_mm + config->de_mm;

    /* 侧偏沿末端局部 X 方向，随底座角一起转入基坐标系。 */
    sin_alpha = sinf(alpha);
    cos_alpha = cosf(alpha);
    result->x_mm = radial_mm * sin_alpha + config->tool_lateral_offset_mm * cos_alpha;
    result->y_mm = radial_mm * cos_alpha - config->tool_lateral_offset_mm * sin_alpha;
    result->z_mm = config->oa_mm + wrist_z_mm - config->ef_mm;

    if (!ArmIk_IsFinite(result->x_mm) ||
        !ArmIk_IsFinite(result->y_mm) ||
        !ArmIk_IsFinite(result->z_mm))
    {
        return ARM_IK_NUMERIC_ERROR;
    }

    return ARM_IK_OK;
}

/*
  函数说明: 把运动学状态码转换为只读诊断字符串。
  调用示例: ArmIk_StatusString(status);
  参数意义: status 为状态码或驱动器诊断快照。
*/
const char *ArmIk_StatusString(ArmIkStatus status)
{
    switch (status)
    {
        case ARM_IK_OK: return "OK";
        case ARM_IK_NULL_POINTER: return "null pointer";
        case ARM_IK_INVALID_CONFIG: return "invalid configuration";
        case ARM_IK_TARGET_TOO_CLOSE: return "target too close";
        case ARM_IK_TARGET_TOO_FAR: return "target too far";
        case ARM_IK_JOINT_LIMIT: return "joint limit";
        case ARM_IK_NUMERIC_ERROR: return "numeric error";
        default: return "unknown status";
    }
}
