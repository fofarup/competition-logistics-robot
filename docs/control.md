# 工创赛物流搬运机器人

这个项目面向工创赛搬运任务，采用麦克纳姆轮底盘和车载机械臂。我的主要工作是电控，包括底盘调试、航向控制、机械臂建模与末端定位，以及后续迭代版的主控板设计和联调。

## 2025 年 8 月参赛版

### 底盘控制

`Core/Src/freertos.c` 创建控制任务，`APP/mytask.c` 负责计算，`component/controll/PID.c` 实现控制器，`APP/CAN_receive.c` 收发电机数据。主要执行链如下。

1. `move_set2()` 更新 X、Y 和航向目标，通过 `S_Curve_Init()` 设置参考轨迹。控制循环调用 `S_Curve_Update()` 平滑推进参考目标。
2. X、Y 位置误差通过 `PID_Cal_Pos1()` 转为平移控制量。航向反馈经过跨 ±180° 处理，通过 `PID_Cal_w()` 形成转向控制量。源码初始化的航向积分增益为零，因此该配置实际以 PD 作用为主。
3. 麦克纳姆轮混合把平移和转向量分配给四个轮子。每个轮子再用速度反馈计算电流命令，由 CAN 下发。整体是位置与航向外环、四轮速度内环。

### 机械臂控制

机械臂是单独的 Keil 工程。串口动作入口在 `BSP/usart_sr_task.c`，末端定位和舵机角换算在 `arm/arm_control.c`。

- `solution_1()`、`ArmControl_SolveAngles()` 对目标坐标求关节角。`ArmControl_JointsToServoAngles()` 将模型角度转换成舵机使用的角度。
- `implement_xyz_timed()` 提供带时间约束的末端定位入口。代码有角度检查、关节运动时间估算和舵机运动参数下发。

## 面向 2027 年的迭代

- 电控包包含 STM32/FreeRTOS 工程、底盘和机械臂模块、上位机通信任务和超声波测距任务。底盘实现可见于 `Task/chassis_task.c`、`Fun/chassis_control.c` 和 `Fun/chassis_mecanum.c`。源码有 HW101 和 OPS9 反馈路径，实际启用方式取决于编译配置。
- 机械臂由串口总线舵机改为 CAN 步进驱动，同步带传动和四轴机构来自项目说明。电控源码包含 `Fun/zdt_can.c`、`Fun/arm_kinematics.c`、`Fun/arm_control.c`。其中有 `ArmControl_MoveBezier()` 接口，比赛任务是否采用该接口待核。
- 已找到嘉立创 EDA 主控板工程和装车照片。DC-DC、CAN、RS-232、CH340 是项目说明中的板卡模块，需在正式发布前逐个核对原理图。另有机械总装、Nano 视觉程序包和比赛现场片段。视觉代码可给整车架构提供背景，个人贡献按电控范围描述。


