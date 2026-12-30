# 室内激光 SLAM 自主导航两轮差速小车

基于 **STM32F103C8T6、ESP32-S3 和 ROS 2 Humble** 的课程项目。小车用二维激光雷达在线建图，支持网页选点导航、键盘手动控制、动态重规划及条件允许时的短退避让。本仓库整理自通过课程验收的源码快照，包含对应工程文件和离线测试。

```text
编码器 / MPU6050 → STM32（测速、里程计、轮速闭环）
                       ↕ USART1 二进制帧
激光雷达 ── UART2 ──→ ESP32-S3（网关）↔ Wi-Fi ↔ 电脑 / WSL
                                                  ↕
                                   ROS 2 / SLAM Toolbox / Nav2
                                                  ↕
                                       浏览器地图、选点和键盘
```

速度指令由导航控制器或网页手动入口产生，经网关转成底板命令。STM32 用编码器反馈独立完成轮速闭环，上位机用里程计和雷达扫描完成定位、建图和重规划。

| 部分 | 工程入口 | 主要职责 |
| --- | --- | --- |
| STM32 底板 | [Keil 工程](stm32/MDK-ARM/mydesign.uvprojx) · [说明](stm32/README.md) · [串口协议](stm32/docs/PROTOCOL.md) | 编码器测速、双轮控制、差速里程计、MPU6050、电压检测、停车保护 |
| ESP32-S3 网关 | [ESP-IDF 工程](esp32/CMakeLists.txt) · [构建配置](esp32/README.md) | 双串口收发、状态遥测、雷达转发、micro-ROS 和无线控制链路 |
| ROS 2 与网页 | [启动脚本](start_web_nav.bat) · [导航入口](test/esp32_ros_lidar_static/tools/click_nav/run_live.py) · [网页源码](test/esp32_ros_lidar_static/tools/click_nav/web/) | LaserScan、TF、SLAM Toolbox、Nav2、浏览器显示与交互 |

`test/` 沿用验收工程中的上位机目录名。它包含上位机运行源码，也包含测试；其中 `build/forward100_guarded_20261209/` 的三份 Python 文件是导航入口依赖的源码。

## 运行与验证

- **网页模拟**：在 Windows 上安装 Python 3 和命名为 `Ubuntu-22.04` 的 WSL 发行版，WSL 内准备 ROS 2 Humble 和 Nav2。从仓库根目录执行 `./start_web_nav.bat /sim /avoid`。模拟通过隔离网络启动，无需连接小车。
- **实车导航**：先准备匹配的底板和网关固件，配置 [ESP32 和上位机网络](esp32/README.md)，在 WSL 准备 Nav2、SLAM Toolbox、micro-ROS Agent 环境。环境就绪后使用 `start_web_nav.bat`；默认启动网页并启用动态避障。`/link-idle` 只采集链路状态。
- **底板离线验证**：在 `stm32` 目录运行 `./tools/workflow.ps1 -Action Doctor` 检查编译工具，然后运行 `./tools/workflow.ps1 -Action Verify`。构建使用 `-Action Build -Configuration Debug`，组合发布和打包使用 `-Action Release`。

## 底盘参考与致谢

底盘电路参考 **imhaozi（立创账号 `32_haozi`）** 的[《泰山派ROS小车》](https://oshwhub.com/32_haozi/taishan-pie-ros-trolley)，主要参考了 STM32 底板的供电、TB6612FNG 电机驱动与编码器接线。感谢原作者分享设计。

本项目在底板上增加 MPU6050，采用 ESP32-S3 作为网关，由电脑运行 ROS 2 建图、导航和网页控制。底板固件的复用范围及实现差异见[参考说明](stm32/docs/REFERENCE_NOTES.md)。原硬件项目页面标注 [CC BY-NC 3.0（署名－非商业性使用）](https://creativecommons.org/licenses/by-nc/3.0/)；这是原项目页面的许可标注。ST HAL/CMSIS 随附各自的许可文件。

课程报告、原始采集日志、预编译固件和本地部署配置留在原验收目录。
