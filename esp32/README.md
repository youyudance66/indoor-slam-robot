# ESP32-S3 网关配置

本目录保存验收版网关应用源码。用 ESP-IDF 的 `esp32s3` 目标构建；设置 `ROBOT_MICROROS_COMPONENT` 指向与 ROS 2 Humble 匹配的 `micro_ros_espidf_component`，再在本目录运行 `idf.py set-target esp32s3` 和 `idf.py build`。`sdkconfig.defaults` 保存项目默认配置。

构建前，在 `main/` 中准备三个本地生成头文件：

| 文件 | 配置来源 |
| --- | --- |
| `wifi_credentials.generated.h` | [生成脚本](../test/esp32_ros_control/tools/prepare_credentials.py) 读取本地 JSON 的 `ssid` 和 `password`，生成 Wi-Fi 配置 |
| `ros_target.generated.h` | 在本地定义 `ROS_AGENT_ADDRESS` 和 `ROS_AGENT_PORT`，使地址和端口与上位机转发配置一致。雷达使用同一目标地址、独立 UDP 8889 端口 |
| `wireless_key.generated.h` | 参考 [wireless_endpoint.c](main/wireless_endpoint.c) 导入由本地部署管理的操作密钥，ESP32 和上位机使用同一份密钥 |

在电脑端，`run_live.py --host ... --robot ...` 可指定主机和小车地址；以本机实际分配的地址为准。上位机操作密钥路径见 [wireless_control.py](../test/esp32_ros_lidar_wheeltrace/tools/wireless_control.py) 的 `KEY_PATH`。Agent 的 WSL 目录可通过 `ROBOT_MICROROS_ROOT` 配置，默认布局见 [run_agent.sh](../test/esp32_ros_control/tools/run_agent.sh)。真实 Wi-Fi 配置 JSON 应存放在仓库外，生成的头文件和密钥不会入库。直接烧录前须先确认本机配置与实车匹配。

`tests/verify_epoch.c` 用主机 C 编译器验证校时状态逻辑：

```bash
gcc -std=c11 -Wall -Wextra -Werror -I main tests/verify_epoch.c main/epoch_sync.c -o verify_epoch
./verify_epoch
```
