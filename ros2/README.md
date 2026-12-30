# ROS 2 上位机

上位机脚本配合 Windows、WSL Ubuntu 22.04 和 ROS 2 Humble 运行。在仓库根目录使用 `./start_web_nav.bat`，参数 `/sim /avoid` 可使用模拟地图和车端模型。

| 目录 | 用途 |
| --- | --- |
| [`navigation/`](navigation/) | Nav2 启动、目标处理、障碍恢复、[网页](navigation/web/)和模拟入口 |
| [`bringup/`](bringup/) | 上位机启动辅助、WSL Agent 地址发现和静置检查 |
| [`bridge/`](bridge/) | micro-ROS Agent、XRCE 转发和底盘通信 |
| [`lidar/`](lidar/) | 雷达收包、解帧与 LaserScan 发布 |
| [`frames/`](frames/) | TF、车身显示和里程计辅助 |
| [`config/`](config/) | 雷达安装参数、SLAM 和 RViz 配置 |
| [`diagnostics/`](diagnostics/) | 位姿采集与历史诊断脚本 |
| [`tests/`](tests/) | 离线测试与隔离的 ROS 集成用例 |

实车配置见 [ESP32-S3 网关说明](../esp32/README.md)，导航及模拟用法见[导航说明](navigation/README.md)。

在 WSL 中，从仓库根目录运行离线测试：

```bash
unshare -Urn bash -c '
  set -e
  ip link set lo up
  source /opt/ros/humble/setup.bash
  unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1
  export PYTHONPATH="$PWD/ros2/navigation:$PWD/ros2/bridge:$PWD/ros2/lidar${PYTHONPATH:+:$PYTHONPATH}"
  python3 -B -m unittest discover -s ros2/tests -p "test_*.py"
'
```