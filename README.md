# 工创赛物流搬运机器人

面向工创赛搬运任务，将麦克纳姆轮底盘、车载机械臂和上位机集成到一台车上。我的工作集中在 STM32 电控，包括 2025 年 8 月参赛版的底盘调试和机械臂控制，以及后续迭代版的执行器升级、自研主控板和整车联调。

**[2025 年 8 月参赛版完整演示（1 分 48 秒）](https://github.com/fofarup/robotics-portfolio/releases/download/demo-v1/logistics-robot.mp4)**

![整车照片](media/robot.jpg)

| | 2025 年 8 月参赛版 | 面向 2027 年赛题的迭代版 |
| --- | --- | --- |
| 底盘 | 四轮麦克纳姆底盘，航向反馈和轮速闭环，CAN 下发电机指令 | 保留麦轮架构，加入独立底盘任务、定位反馈选项和测距任务 |
| 机械臂 | 串口总线舵机，末端坐标求解到关节角 | CAN 步进驱动，同步带传动，四轴机构 |
| 电控 | 底盘、机械臂各有一套 Keil 工程 | STM32 与 FreeRTOS 电控工程、自研主控板、Nano 视觉上位机 |

## 项目架构

```mermaid
flowchart LR
  Nano["Nano 视觉与任务程序"] --> STM["STM32 控制任务"]
  IMU["航向、定位与超声波反馈"] --> STM
  STM --> Chassis["麦克纳姆轮底盘"]
  STM --> Arm["CAN 步进驱动机械臂"]
  Board["自研主控板"] --- STM
```

- 2025 固件：[底盘](firmware/2025/chassis) · [机械臂](firmware/2025/arm)
- 迭代版：[电控](firmware/iteration) · [Nano 视觉](vision) · [嘉立创 EDA 主控板](hardware/biao_car.eprj2)
- [控制算法与代码入口](docs/control.md) · [照片](media) · [比赛及调试视频、机械总装](https://github.com/fofarup/competition-logistics-robot/releases/tag/showcase-v1)

## 自研主控板

| PCB 布线 | 3D 渲染 |
| :---: | :---: |
| <a href="media/controller-pcb-layout.jpg"><img src="media/controller-pcb-layout.jpg" alt="主控板 PCB 布线图" width="340"></a> | <a href="media/controller-3d-render.jpg"><img src="media/controller-3d-render.jpg" alt="主控板 3D 渲染图" width="340"></a> |

<p align="center">
  <a href="media/controller-installed.jpg"><img src="media/controller-installed.jpg" alt="主控板装车实拍" width="440"></a><br>
  <sub>主控板装车实拍</sub>
</p>

[嘉立创 EDA 工程文件](hardware/biao_car.eprj2)

Keil 工程入口为各固件目录下 MDK-ARM 中的 .uvprojx 文件。程序依赖对应实车的接线、CAN 节点和标定参数。本次按保存的工程发布，未重新编译或上车验证。
