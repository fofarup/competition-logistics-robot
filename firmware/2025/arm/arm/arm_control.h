#ifndef __ARM_CONTROL_H__
#define __ARM_CONTROL_H__

/*
 * 机械臂控制系统
 * 实现机械臂位置控制
 * 包含：运动学逆解算、多轴协调控制
 */


#include <stdint.h>
#include <math.h>

// 系统常量定义
#ifndef PI
    #define PI               3.14159265358979f
#endif
#define ABS(x) ((x>0) ? (x) : (-x))    // 取绝对值宏定义
#define ARM_LENGTH 150.0f               // 机械臂臂长(mm)
#define star_delay 15

/* 舵机轴顺序：大臂(ID0)、小臂(ID1)、底座(ID2)。 */
#define ARM_SERVO_COUNT       3U
#define ARM_SERVO_LOW_ID      0U
#define ARM_SERVO_HIGH_ID     1U
#define ARM_SERVO_ROT_ID      2U

/* 旧 implement_xyz() 接口使用的默认动作时间。 */
#define ARM_DEFAULT_MOVE_TIME_S 1.0f

/* FSUS 的 t_acc/t_dec 单位为 ms，舵机驱动器要求至少 20 ms。 */
#define ARM_SERVO_MIN_RAMP_MS 20U
#define ARM_SERVO_MAX_RAMP_MS 65535U

// 空间位置结构体 - 用于位置控制
struct Position_t {
    float x;      // X轴空间坐标(mm)
    float y;      // Y轴空间坐标(mm)
    float z;      // Z轴空间坐标(mm)
};

// 关节角度结构体 - 运动学逆解的输出
struct Angle_t {
    float rot;        // 底座旋转角度(度) - 实现XY平面定位
    float low;        // 大臂关节角度(度) - 控制机械臂高度和伸展
    float high;       // 小臂关节角度(度) - 配合大臂实现末端定位
};

// 机械臂主控制结构体
struct RobotArm_t {
    struct Position_t target;           // 目标位置坐标
    struct Position_t current;          // 当前位置坐标
    struct Angle_t angle;               // 关节角度 - 由逆运动学计算得到
	  struct Angle_t current_angle;
};

// 类型别名定义
typedef struct Position_t Position_t;
typedef struct Angle_t Angle_t;
typedef struct RobotArm_t RobotArm_t;

/* 时间同步计算结果；角速度/角加速度单位分别为 deg/s、deg/s^2。 */
typedef struct
{
    float distance_deg;
    float acceleration_deg_s2;
    float deceleration_deg_s2;
    float velocity_deg_s;
    uint16_t t_acc_ms;
    uint16_t t_dec_ms;
    float predicted_time_s;
} ArmServoProfile;

typedef struct
{
    float requested_time_s;
    ArmServoProfile servo[ARM_SERVO_COUNT];
} ArmTimedMotionProfile;

typedef enum
{
    ARM_CONTROL_OK = 0,
    ARM_CONTROL_INVALID_ARGUMENT,
    ARM_CONTROL_UNREACHABLE,
    ARM_CONTROL_TIME_UNACHIEVABLE,
    ARM_CONTROL_SERVO_ERROR
} ArmControlStatus;

/**
 * 机械臂控制系统核心函数
 */

/**
 * @brief 运动学逆解算函数
 * @param arm 机械臂控制结构体指针
 * @return 返回1表示逆解成功，返回0表示坐标不可达或参数为空
 * 
 * 功能：
 * 1. 将空间直角坐标(x,y,z)转换为关节角度
 * 2. 计算底座旋转角度、大臂角度和小臂角度
 * 3. 检查二连杆几何是否可达
 * 4. 不负责发送舵机指令；发送由 implement_xyz_timed() 完成
 */
int solution_1(RobotArm_t* arm);

/**
 * @brief 位置控制函数
 * @param x,y,z 目标位置空间坐标(mm)
 * 
 * 功能：
 * 1. 设置运动目标点
 * 2. 计算关节角度
 * 3. 控制舵机运动到指定位置
 */
/* 给定末端坐标和总时间，三个舵机同时启动并按同一时间结束。 */
ArmControlStatus implement_xyz_timed(float x, float y, float z,
                                      float time_s);

/* 兼容旧代码：使用 ARM_DEFAULT_MOVE_TIME_S。 */
void implement_xyz(float x, float y, float z);

/* 读取最近一次动作计算出的每个舵机 A/D/V 和预测时间。 */
ArmControlStatus ArmControl_GetLastProfile(ArmTimedMotionProfile *profile);

#endif
