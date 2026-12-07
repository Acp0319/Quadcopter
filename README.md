# Quadcopter 四轴飞行器课程设计

基于STM32的四轴飞行器综合课程设计项目。

## 硬件组成

| 部分 | 使用的硬件 |
| --- | --- |
| 主控 | ST NUCLEO-F401RE 开发板，STM32F401RE |
| 传感器 | GY87 |
| 遥控输入 | 支持PPM输出的接收机 |
| 动力部分 | 四路电调及无刷电机 |
| 无线通信 | 串口透传蓝牙模块 |

## 主要功能

- 通过I2C读取传感器，获得加速度计、陀螺仪、磁力计的原始数据。  
- 提供电脑端的Python校准脚本；固件使用校准参数完成数据校正、单位换算和坐标转换。  
- 使用九轴Madgwick算法计算四元数和欧拉角；机体系为FRD，参考系为磁NED。  
- 接收并解析PPM遥控信号。  
- 姿态外环P、角速度内环PID、四电机混控，以及手势解锁和失联上锁。  
- USART1支持校准、工作及PID波形调试模式，可配合匿名上位机V7.3使用。  

## 开发与使用

本项目主要使用C语言。任务调度使用µCOS-Ⅱ，并保留SEGGER SystemView/RTT跟踪支持。

使用Keil µVision 5。安装相应工具后，打开`Project.uvprojx`编译，并根据实际调试器配置下载。

校准脚本使用Python 3和NumPy，读取`Calibration/Data`中的CSV。

## 目录说明

| 目录 | 内容 |
| --- | --- |
| `User/` | 应用任务、外设初始化、传感器与控制函数、项目参数 |
| `Cfg/` | µCOS-Ⅱ配置 |
| `Core/` | µCOS-Ⅱ内核源码 |
| `Port/` | Cortex-M4系统移植代码 |
| `Start/` | 启动文件、系统时钟和CMSIS/器件头文件 |
| `SEGGER/` | SystemView/RTT跟踪相关代码 |
| `Calibration/` | Python校准脚本及校准数据 |
| `LICENSES/` | 第三方许可证文本 |

## 第三方组件

µCOS-Ⅱ内核采用Apache License 2.0，许可证全文见 [LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt)。ARM CMSIS、ST器件支持文件及SEGGER组件保留各自源码中的版权和许可声明。第三方许可证分别适用于对应组件。
