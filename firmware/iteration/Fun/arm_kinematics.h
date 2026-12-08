/*
  程序说明: 机械臂几何模型、臂长配置、正运动学、逆运动学与限位校验。 本文件声明接口与数据类型。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-29
*/

#ifndef ARM_KINEMATICS_H
#define ARM_KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum
{
    ARM_IK_OK = 0,                   /* 解算成功 */
    ARM_IK_NULL_POINTER,             /* 传入了空指针 */
    ARM_IK_INVALID_CONFIG,           /* 几何参数或限位配置非法 */
    ARM_IK_TARGET_TOO_CLOSE,         /* 目标点在几何最小可达半径以内 */
    ARM_IK_TARGET_TOO_FAR,           /* 目标点超过几何最大可达半径 */
    ARM_IK_JOINT_LIMIT,              /* 解存在，但至少一个关节超出机械限位 */
    ARM_IK_NUMERIC_ERROR             /* 输入为 NaN/Inf 或发生数值异常 */
} ArmIkStatus;

/* 同一个 XYZ 可能对应底座两侧的不同姿态。 */
typedef enum
{
    ARM_IK_RADIAL_POSITIVE = 0,
    ARM_IK_RADIAL_NEGATIVE = 1
} ArmIkRadialBranch;

/* 机械关节角。Gamma 是几何内角 ABD，不是从零开始的电机角度。 */
typedef struct
{
    float alpha_deg;
    float beta_deg;
    float gamma_deg;
} ArmJointAngles;

typedef struct
{
    float x_mm;
    float y_mm;
    float z_mm;
} ArmCartesianPosition;

/*
 * 单个关节的机械限位。上下限可分别启用，未实测的限位不应擅自启用。
 * 限位只属于关节/机构层，与电机 CW/CCW、减速比及 CAN 地址无关。
 */
typedef struct
{
    float min_deg;
    float max_deg;
    uint8_t min_enabled;
    uint8_t max_enabled;
} ArmJointLimit;

typedef struct
{
    /* 与实物 O-A-B-C-D-E-F 一一对应；F 为摄像头中心；0 度时 DE 水平、EF 向下，尺寸单位 mm。 */
    float oa_mm;                 /* O 到肩轴 A 的竖直高度。 */
    float ab_mm;                 /* 大臂 A-B。 */
    float bc_mm;                 /* 固定折弯小臂的 B-C 段。 */
    float cd_mm;                 /* 固定折弯小臂的 C-D 段。 */
    float bcd_angle_deg;         /* C 点固定内角，单位度。 */
    float de_mm;                 /* 末端 0 度时 D 到 F 的水平向外偏移。 */
    float ef_mm;                 /* 末端 0 度时 D 到 F 的竖直向下偏移。 */
    float tool_lateral_offset_mm; /* 末端局部侧向偏移；底座零位时负数向 -X，正数向 +X，随底座旋转。 */

    ArmJointLimit alpha_limit;
    ArmJointLimit beta_limit;
    ArmJointLimit gamma_limit;
} ArmIkConfig;

/*
  函数说明: 装载实际臂长、DE 水平且 EF 向下时的 F 点偏置和关节限位。
  调用示例: ArmIk_LoadDefaultConfig(config);
  参数意义: config 为对应模块的配置结构。
*/
void ArmIk_LoadDefaultConfig(ArmIkConfig *config);

/*
  函数说明: 由固定折弯结构计算等效臂长 BD 和 AB、CD 均水平时的零位内角 ABD。
  调用示例: status = ArmIk_GetForearmGeometry(config, &bd_mm, &zero_gamma_deg);
  参数意义: config 为实际尺寸；bd_mm 输出轴心距，mm；zero_gamma_deg 输出零位角，度。
            两个输出指针可分别为 NULL，但不能同时为 NULL；不修改配置。
*/
ArmIkStatus ArmIk_GetForearmGeometry(const ArmIkConfig *config,
                                   float *bd_mm, float *zero_gamma_deg);

/*
  函数说明: 检查三个几何关节角是否有限且处于机械限位内。
  调用示例: ArmIk_ValidateJoints(config, joints);
  参数意义: config 为对应模块的配置结构。
            joints 为三个几何关节角，度。
*/
ArmIkStatus ArmIk_ValidateJoints(const ArmIkConfig *config,
                                 const ArmJointAngles *joints);

/*
  函数说明: 按默认正径向分支求机械臂基坐标系摄像头 F 点 XYZ 对应的三个关节角。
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
                        ArmJointAngles *result);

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
                              ArmJointAngles *result);

/*
  函数说明: 由三个几何关节角计算 DE 水平、EF 向下时摄像头中心 F 的 XYZ 坐标。
  调用示例: ArmIk_Forward(config, joints, result);
  参数意义: config 为对应模块的配置结构。
            joints 为三个几何关节角，度。
            result 为输出计算结果。
*/
ArmIkStatus ArmIk_Forward(const ArmIkConfig *config,
                          const ArmJointAngles *joints,
                          ArmCartesianPosition *result);

/*
  函数说明: 把运动学状态码转换为只读诊断字符串。
  调用示例: ArmIk_StatusString(status);
  参数意义: status 为状态码或驱动器诊断快照。
*/
const char *ArmIk_StatusString(ArmIkStatus status);

#ifdef __cplusplus
}
#endif

#endif /* ARM_KINEMATICS_H */
