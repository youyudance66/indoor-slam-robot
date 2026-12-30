# 参考来源与复用范围

底盘硬件参考 **imhaozi（立创账号 `32_haozi`）** 的[《泰山派 ROS 小车》](https://oshwhub.com/32_haozi/taishan-pie-ros-trolley)。软件参考同一作者的 [TspRosCar](https://gitee.com/imhaozi/TspRosCar)，对照版本为 `64f53d8498ac2627431a8a10121ccecb82cc04e0`。

| 来源 | 参考或复用内容 |
| --- | --- |
| 底盘原理图与 `2.Firmware/RosCarBase` | 参考供电、电压采样、TB6612FNG 驱动、电机和编码器的引脚及外设配置。当前引脚见[底板说明](../README.md)，轮径、轮距和控制参数见 [`robot_config.h`](../App/Inc/robot_config.h)。 |
| `RosCarBase/MDK-ARM/startup_stm32f103xb.s` | 沿用 ST 的 Keil 启动汇编并保留版权，栈由 1 KiB 调整为 4 KiB。工程配置见 [Keil 构建说明](development/KEIL5_MIGRATION.md)。 |
| `RosCarWs/src/base_ctrl_pkg/src/base_ctrl.cpp` | 参考差速运动学和轮差里程计的计算方法。本项目在 STM32 中实现轮速分配和位姿积分。 |
| `RosCarWs/src/lidar_pkg/src/m1c1_mini.cpp` | 参考 M1C1 Mini 的帧格式、距离采样和角度修正规则。现有链路由 [ESP32](../../esp32/main/lidar_bridge.c)接收雷达串口数据，由 [ROS 2 上位机](../../ros2/lidar/)组帧并发布扫描。 |

轮速闭环、停车保护、MPU6050 数据处理、ESP32 网关和 ROS 2 上位机集成采用本项目实现。底板与网关使用本项目的[串口协议](PROTOCOL.md)，不兼容 TspRosCar 的 ROS 1 底盘短帧。

原硬件页面标注 [CC BY-NC 3.0](https://creativecommons.org/licenses/by-nc/3.0/)；该标注适用于原硬件页面，不作为软件许可。随本项目分发的 ST HAL/CMSIS 和启动文件保留各自的版权与许可说明。
