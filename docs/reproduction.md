# 复现指南

## 不连接小车

在 Windows 安装 Python 3 和名为 `Ubuntu-22.04` 的 WSL 发行版，在 WSL 安装 ROS 2 Humble、Nav2 和相应消息包。从仓库根目录运行：

```powershell
.\start_web_nav.bat /sim /avoid
```

脚本使用仓库自带的房间地图和车端模型，通过隔离网络启动 Nav2 和网页。网页可选点、看路线、显示代价地图及使用键盘。该模式用于验证上位机交互与导航流程，不使用实际雷达或实车网络。ROS 2 测试命令见[上位机说明](../ros2/README.md)。

## 构建固件与运行实车

- **STM32**：仓库包含应用源码、Keil 工程和 CubeMX 配置。安装 [STM32 构建工具](../stm32/README.md#2-用keil5打开并编译)后，在 `stm32/` 中运行 `./tools/workflow.ps1 -Action Verify` 和 `./tools/workflow.ps1 -Action Build -Configuration Debug`。生成的 HEX 和 BIN 位于 `stm32/artifacts/firmware/`。
- **ESP32-S3**：按[网关配置](../esp32/README.md)准备 ESP-IDF、与 Humble 匹配的 micro-ROS 组件，以及本机生成的 Wi-Fi、Agent 目标地址和操作密钥头文件。仓库未锁定 ESP-IDF、micro-ROS 组件与 Agent 的完整版本组合，不保证不同工具链生成相同固件。
- **上位机与实车**：在 WSL 准备 SLAM Toolbox、Nav2 和 micro-ROS Agent；按[网关接口](../stm32/docs/ESP32_MICROROS.md)连接底板与 ESP32。启动脚本默认使用项目配置的网络地址。首次联通可从仓库根目录指定两个地址、静置检查；将示例地址替换为实际地址：

```powershell
python -B .\ros2\navigation\run_live.py --host 192.168.1.10 --robot 192.168.1.20 --observe-seconds 45
```

静置检查通过、确认已烧录匹配的网关固件后，用相同地址启动网页导航：

```powershell
python -B .\ros2\navigation\run_live.py --host 192.168.1.10 --robot 192.168.1.20 --confirm-demo-image --web --auto-avoid
```

更多选项见[实车导航说明](../ros2/navigation/README.md)。更换底盘或雷达安装位置时，应复核电机方向、轮径轮距和雷达外参。

软件可在同类硬件上移植。仓库提供接线与协议说明，不包含用于加工同款 PCB 的原理图和制造文件；实车效果还取决于装配、标定及网络条件。

## 本地生成的文件

Wi-Fi 配置、操作密钥和主机网络设置按部署环境生成。实际部署生成的 ESP32 固件可能内嵌这些凭据，烧录镜像应在对应环境构建。STM32 镜像同样从源码生成。原始日志用于诊断具体场地和链路，可能包含室内地图、地址及运行记录；仓库提供模拟地图和离线测试用于验证功能。
