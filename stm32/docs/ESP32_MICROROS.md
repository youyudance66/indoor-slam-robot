## 2026-11-19 独立 ROS 控制版：0.1.1 已烧录，静态和受控重连通过

用户已批准 `test/esp32_ros_control`。实际入口为 `/robot/cmd_vel_stamped` (`TwistStamped`)，消息年龄 ≤200ms、原始发送时戳后 300ms 到期，初始限速 ±0.1m/s、±1rad/s。仅 USB 当前随机挑战值允许使能，等待会话/ARM ACK 和已使能反馈；断线/故障/超时停车，重连不自动 ARM。下文 `/cmd_vel` 和使能服务是早期接口设想，本控制版没有实现它们。

6 组 C、19 项 Python、实际 STM32 App 联动和 7 组 WSL ASan/UBSan 检查通过，实际 microXRCE 收包也已覆盖；IDF 6.0.0 构建、镜像校验及源码指纹核对通过。新包为 `test/esp32_ros_control/artifacts/control_20261119`，未改底板和已验收只读版。用户在架空、COM3、PWR 断开、分别供电条件下完成 969088 字节烧录，Hash verified。

烧录后 15 秒只读串口和 Agent 在线 25 秒静态检查完成：控制始终 DISARMED，速度/目标/PWM 为零，编码器左 725/右 -369 不变，faults=0，UART 错误未新增。ROS 四路计数为 odom/imu/battery 各 347、diagnostics 18；控制订阅可见，命令发布者为 0。窗口前已有 STM32 tx_drops=3570、sync_errors=1，采集中未增；一次 ping 重试成功且未掉会话。时戳观察约 -86～214 ms，只证明现有遥测观察标准通过，严格控制时戳门控仍待实测。

此后发现后台多次 ROS 会话重连和原 Agent 退出；恢复后并发 15 秒观察再次通过，odom/imu/battery/diagnostics 分别 153/151/156/8 帧。但第二个 Agent 随后也退出，现已由两份 core 确认 SIGSEGV，第二次工具退出码 139，栈涉及 `GraphCache::associate_writer` 的实体关联。所有短窗口仅证明当时状态，不能宣称长时间稳定。控制全程未 ARM，双轮输出/故障为零、计数不变。

新 0.1.1 保留随机 boot seed，在每次 RMW options/context 尝试前更新非零 client key，避免继承清理不完整的旧 DDS 实体。localhost 同版本对照中，同 key 重建失败，新 key 成功；事后 WSL 转储确认同 key 对照与原实车在 `librmw_dds_common.so+0x6381` 发生 SIGSEGV。旧实车如何进入不完整清理的完整因果链仍未证明。Windows 7 组 C/19 项 Python、STM32 假 HAL 联动、WSL 8 组 sanitizer/adapter、IDF 构建、77 项输入指纹及镜像校验通过，独立复核无 Critical/Important 问题。200 ms 门控、原时戳后 300 ms 有效期及重连不自动使能规则未变。

0.1.1 包为 `test/esp32_ros_control/artifacts/context_key_20261119`，合并镜像 969216 字节、SHA-256 `0253bb2a2161593a00b650c143009da531d8431d20c8548f433b30cca66afc03`；用户已用 COM3 烧录并校验。静态两轮零输出；Agent 受控暂停约 8 秒并恢复后，旧客户端与图实体清理，ESP32 使用新 key 重连，未自动使能。重连后 75 秒四路 ROS 遥测通过，Agent 360 秒测试窗口内无崩溃；本轮未覆盖异常清理和长期可靠性。Agent 已主动退出，8888/18891/18892 无监听，COM3 已关闭。下一轮先恢复 Agent 后由用户做无速度输入握手，严格时戳与实物运动仍待验收。旧包和构建 manifest 保持原样。证据在 `test/esp32_ros_control/build/`。

最新停点及烧录命令见 `test/ROS_CONTROL_CHECKPOINT_2026-11-19.md`，细节见新控制工程 README。下方按日期保留历史阶段说明。

## 2026-11-14 下一阶段准备：只读ROS遥测软件通过，等待用户烧录

新独立工程 `test/esp32_ros_telemetry` 已完成：81→电池/诊断、83→校准新鲜IMU、84→控制采样里程计，含采样时戳映射/epoch同步、u32回绕/重启处理、过期和重复过滤、重连水位。继续仅02/06查询；无运动/ARM/参数入口，无TF。保留原探针及40/40实物验收记录。

Windows三组C/11项Python、WSL真实Humble消息与纯C ASan/UBSan、4话题40条序列化fixture及独立IDF6.0构建通过。实际micro-ROS资源6pub/1sub、UDP MTU1400；43项输入核对、合并分段和镜像checksum/hash通过。odom协方差为暂定保守值，IMU传感器协方差未知，不能宣称实测精度。

**新遥测固件尚未烧录/实物验收，当前板上仍为旧micro-ROS静止探针。** 新文件 `test/esp32_ros_telemetry/artifacts/robot_ros_telemetry_merged.bin`，0x0、960880字节、SHA256=eb7b0ad7a679da0cc49cc7867100972f6fb52fba9dbc83b95aac4ac1619f4e94。用户COM3烧录后做有界静止遥测验收及Agent恢复；保持PWR断开备用线、ESP USB/底板独立供电、原手机热点及精确防火墙规则。助手本阶段未访问串口、未烧录/复位/ARM/运动，STM32 HEX仍8666cd4caad39b1ac03675a963d2cc91258bf5f12003c6ef7aebd44943a97e08，无后台Agent/观察器。

详细构建/测试/下一步命令见新项目README；证据build/host_regression_20261114.json、wsl_regression_20261114.json、telemetry_build_20261114_215500.log和artifacts/build_manifest.json。固件含私有网络信息，仅本机使用。下方“下一步实现只读遥测”为历史阶段，现已完成软件准备。

## 2026-11-14 晚间实物通过：micro-ROS双向消息及Agent停止恢复

用户已COM3烧录micro-ROS新镜像（928656字节，esptool5.3.1报告Hash verified及RTS复位），本地BIN仍匹配SHA256=a5a5bd610411dcfa322f4ec827148c3e8e640604c205d3aea4b2bb4afd8cfce4。助手无烧录、复位、ARM或运动操作。此后只读COM3确认新ROS_LINK报告、Wi-Fi ONLINE、UART LINK_OK；首次8秒基线为WAIT_AGENT，符合服务尚未启动。

WSL Agent8888首次启动后，domain0观察器20秒收到20个心跳、20/20当前随机token回复，节点/robot_probe/link_probe；RTT最大48.779ms，无倒退/重复心跳或未知/迟到回复。停止Agent后ESP销毁实体并回到WAIT_AGENT，sessions1/agent_losses1。重启同端口Agent后，不复位ESP、不改线或重烧，观察器再20秒收到20个心跳、20/20新token回复，最大RTT61.875ms；sessions升2、总echo_rx/tx升40。结束再停Agent，ESP回WAIT_AGENT、agent_losses2、create/publish/cleanup_errors均0。共40/40诊断往返、40个观察器心跳，恢复自动完成；不把Agent停止后的WAIT_AGENT当故障。

三段只读采集共77条完整UART报告全部LINK_OK、DISARM、faults0、两轮速度/目标/PWM0，计数固定左-234/右-411；UART/校验/溢出/ACK/控制时序等所查计数全0。Wi-Fi各段持续ONLINE，attempts3/disconnects2为采集前启动基线，采集中未增；ESP10.90.77.96、WSL10.90.77.10。两轮并发未观察到ESP/STM32复位，client_key2159014799保持、uptime递增。USB重新打开时保留的旧不完整控制台行已按完整JSON边界排除并在分析里记录，不把它误判为二进制UART错误。采集间隙未监控，不宣称长期稳定性或网络运动停车通过。

Agent两次SIGINT正常结束（返回-2），观察器均退出0，UDP8888已释放；COM3采集关闭，串口写入0、无助手复位请求。当前板上为micro-ROS静止探针，不再是旧RUDP固件。保持PWR断开的备用线束、ESP USB/底板独立供电和手机热点。软件build_manifest保留构建时hardware=false快照，真实烧录/验收另记，不修改旧构建证据。STM32源码/固件本轮未改，debug HEX仍8666cd4caad39b1ac03675a963d2cc91258bf5f12003c6ef7aebd44943a97e08。

下一步先实现只读底板遥测→ROS消息映射（新鲜84里程、83 IMU、81电池/诊断），继续保留运动命令隔离；本轮仅UInt32诊断往返，没有接入/odom、/imu/data_raw、/cmd_vel或网络运动。已有UDP与本次短测无需重复；正式网关的时戳、QoS、轴向、Agent断线行为和硬件验收需分别处理。无需用户重烧现有探针、再建防火墙规则或运动。

证据：mydesign/build/logs/esp32_microros_hardware_20261114_analysis.json，分析脚本analyze_microros_hardware_20261114.py；用户烧录记录esp32_microros_user_flash_20261114.json。初始esp32_microros_initial_20261114_212536.*，首轮esp32_microros_live_20261114_212619*，恢复esp32_microros_recovery_20261114_212741*（每段原始BIN/TXT、采集元数据、Agent/观察器/events完整保留）。下方“待烧录/未ROS验收”均为历史阶段，以本段为准。

## 2026-11-14 晚间恢复：micro-ROS静止探针已构建核验，等待用户烧录

用户确认两板已上电并已让电脑连回原手机热点。ESP仍COM3/IP10.90.77.96，WSL重新具备10.90.77.10/24，已有精确Hyper-V UDP8888规则保留。5秒只读USB样本中UART LINK_OK、底板故障0、速度/目标/PWM0、计数左16右21保持；ESP已有UART1未增长。未启动回显时UDP WAIT_REPLY/超时为预期，电脑回热点前还有发送失败，未将此样本用于重复UDP验收。串口已关闭。

WSL官方IDF6.0环境已继续完成构建：host工具62包、micro-ROS交叉库65包完成，应用最终build退出0。源码归档缺Git元数据，手动环境补齐官方activate.py同值的ESP_IDF_VERSION=6.0.0；CMake使用MINIMAL_BUILD，只构建实际依赖。Git TLS中断后按上游指定分支精确提交下载官方归档，21个源版本及哈希已记录。SDK/组件受跟踪源码未改。应用编译发现清理API的warn_unused_result错误，改为实际检查并记录cleanup_errors，保留编译告警策略。

新固件：`C:/Users/LLL/Desktop/ROS小车/test/esp32_microros_probe/artifacts/robot_microros_probe_merged.bin`，0x0、928656字节，SHA256=a5a5bd610411dcfa322f4ec827148c3e8e640604c205d3aea4b2bb4afd8cfce4。13项硬件配置、26项源码/私有输入、凭据和目标匹配、三段合并逐字节、镜像checksum/hash及Windows esptool5.3.1读取核验通过；UART/Wi-Fi C回归和8项Python检查通过。ROS对象无UART命令入口。BIN/ELF含私有Wi-Fi凭据，仅本机使用。归档SDK的内嵌IDF字符串HEAD-HASH-NOTFOUND已明确记录，实际6.0官方归档哈希在manifest；上游SDK/ROS编译警告完整保留，不声称全程零warning。

**等待用户COM3烧录，尚未烧录/通过ESP实物ROS验收。板上仍为旧UDP固件；STM32本轮未改、未重建。** 保持PWR断开的备用端子线、ESP USB/底板独立供电，烧录由用户执行。下一步：用户烧录后启动有界WSL Agent8888和domain0观察器，USB只读并发确认UART/Wi-Fi/ROS；再做Agent停止/恢复，全程静止、不ARM/不运动。Agent和8888/18889当前无监听，构建已结束，COM3未占用。

证据：mydesign/build/logs/esp32_microros_build_verification_20261114.json、esp32_microros_source_validation_20261114.json、esp32_microros_ros_object_symbols_20261114.txt、probe_build_20261114_211939.log、probe_host_regression_resume_20261114.log、microros_sources_manifest_20261114.json、microros_host_sources_20261114.json；新项目artifacts/build_manifest.json。详细烧录和构建环境见新项目README。此前17:35暂停点已被本次恢复撤销，下方旧记录仅作历史。

## 2026-11-14 17:35 用户要求暂停：micro-ROS软件准备已保存

WSL Humble Agent已构建并通过启动/退出检查；观察器主机模拟8次往返通过。独立ESP静止ROS源码、WSL IDF6.0与必要S3库已准备，官方Python依赖安装已完成。首次固件构建因缺约束在配置前失败，安装依赖后尚未复跑；**没有可烧录的micro-ROS BIN，也没有ESP实物ROS验收**。板上仍为已通过45/45实测的UDP固件，STM32本轮未改。暂停时无构建/Agent/观察器进程，8888/18889无监听，COM3无采集；本阶段无助手烧录/复位/运动。

详细恢复步骤、工具路径、下载哈希和下一项工作见 `C:/Users/LLL/Desktop/ROS小车/test/PAUSE_MICROROS_2026-11-14.md`；暂停审计为mydesign/build/logs/microros_pause_audit_20261114.json。下次从干净WSL环境重跑ESP构建开始，不重做已通过UDP短测。以下旧状态为历史，以本段和专门恢复文件为准。

# STM32 ↔ ESP32 micro-ROS 对接契约

> 2026-11-14当前：用户创建仅ESP10.90.77.96→WSL10.90.77.10:8888的Hyper-V UDP规则后，真实WSL回显30包＋重启恢复15包均被ESP逐包收到，共45/45；服务在线无新增超时，RTT10～110ms。停止服务出现预期WAIT_REPLY/超时，恢复自动成功。55条UART全部LINK_OK、底板DISARM/故障0/速度目标PWM0，计数左-45右-298保持，已有通信错误未增。COM3与回显已关闭；无需重烧/改线，规则保留。下一步核对micro-ROS Humble与IDF6.1兼容性、准备Agent，尚无ROS验收或运动。证据mydesign/build/logs/esp32_udp_hardware_20261114_164447_analysis.json，完整恢复点见SESSION_CHECKPOINT顶部；下方待放行段落为历史记录。

> 2026-11-14当前：UDP固件已由用户COM3烧录，保持PWR断开线束、ESP USB/底板分别供电。只读并发UART/Wi-Fi正常，底板DISARM/故障0/速度目标PWM0，已有通信错误未增。Windows临时UDP回显9次往返成功；WSL回显30秒0包、eth2抓包12秒0包。Hyper-V WSL防火墙默认入站Block且无UDP8888规则；待用户在管理员PowerShell添加仅ESP10.90.77.96→WSL10.90.77.10:8888的入站规则，再重跑WSL回显/停止/恢复。当前未改防火墙、未接Agent、不运动。COM3与回显均已关闭。命令、回滚及证据见SESSION_CHECKPOINT顶部和mydesign/build/logs/esp32_udp_hardware_20261114_analysis.json。此前“隔离后再烧录”是准备阶段预案，已由用户确认的PWR断开独立供电条件下不断电烧录替代。

> 2026-11-14下一步已准备：独立test/esp32_udp_probe新增ESP主动RUDP/1→WSL8888回显诊断，保留UART02/06白名单。C/Python检查、WSL本机3次实际传输代码往返、ESP-IDF6.1构建与镜像核验通过，待用户烧录877888字节新BIN并实测Wi-Fi UDP；当前未安装Agent/接入ROS，STM32未改。诊断协议不是XRCE-DDS，无运动命令。回显服务结束释放8888后才可启动Agent；后续micro-ROS与IDF兼容性仍需核验。证据build/logs/esp32_udp_probe_build_20261114_verification.json，步骤见test/esp32_udp_probe/README.md和SESSION_CHECKPOINT顶部。

> 2026-11-14最新：手机热点与底板UART并发静止样本通过；人为关闭手机热点约5秒再开，观察到约16秒非在线后自动恢复，IP仍10.90.77.96。81条完整UART均LINK_OK，底板DISARM/无故障/速度目标PWM0，已有通信错误计数未增；重连后Windows/WSL各ping3/3成功。完整UDP/micro-ROS和网络运动断线停车仍待验证，下一步准备软件环境，未安装Agent或修改网络。证据build/logs/esp32_phone_wifi_uart_20261114_160450_analysis.json、esp32_phone_hotspot_cycle_20261114_160641_analysis.json、esp32_phone_hotspot_cycle_ping_20261114.json；完整恢复点在test/SESSION_CHECKPOINT_2026-11-08.md顶部。

> 2026-11-14最新实测：手机热点ESP固件已由用户烧录，独立USB15秒采样持续ONLINE，IP10.90.77.96；Windows和WSL均ping3/3成功，WSL同网段直连。原移动热点的WSL网段可达问题在共同手机网络下消失，但完整UDP和micro-ROS尚未验收。底板按烧录步骤关闭断线，UART WAITING为预期，下一步断电接回PWR断开的备用线、分别供电后检验手机Wi-Fi/UART并发。详见test/SESSION_CHECKPOINT_2026-11-08.md及build/logs/esp32_phone_wifi_runtime_20261114_155947_analysis.json、esp32_phone_hotspot_ping_20261114.json。

> 2026-11-14当前网络选择更新：用户改用电脑与ESP共同连接手机2.4GHz热点。电脑已连，WSL mirrored映射出手机网段并ping网关2/2成功；ESP手机凭据只读探针已构建核验、尚待用户COM3烧录及链路实测（869488字节、0x0、SHA256=cdc532901726a536e638bfa6725a91f45da80f767a138e8b3532664c7b6af931）。原Windows移动热点未映射到WSL的问题保留证据，暂不采用Windows UDP中转。完整ESP↔WSL UDP及ROS尚未验收；micro-ROS Humble组件当前列出IDF5.2～6.0测试范围，本机6.1兼容性仍需验证。

> 2026-11-14热点重连实测通过：用户关闭约5秒后开启，采样观察到约29秒CONNECTING后自动恢复，新IP为192.168.137.247。80条UART全部LINK_OK，断网时29条仍正常；底板DISARM/故障0/双轮速度目标PWM0，已有UART及校验错误未增。COM3采集已结束关闭，无需重烧。Windows可达新IP，WSL已是mirrored但缺少热点网段路由、仍不可达；下一步定位并验证UDP传输，不发运动。证据见checkpoint顶部及mydesign/build/logs/esp32_hotspot_cycle_20261114_153822_analysis.json、wsl_hotspot_route_diagnostic_20261114.json。

本次交付STM32固件和接口，不包含ESP-IDF工程、WSL2环境安装或SLAM导航配置。以用户最新架构取代任务文档早期的双TCP透传：电脑WSL2 ROS 2 ↔ micro-ROS Agent ↔ ESP32 micro-ROS节点 ↔ USART1 ↔ STM32实时底盘。micro-ROS在ESP32运行；STM32使用本工程AA55协议。

## 1. 接线与复用

2026-11-14当前台架方案更新：用户另有PWR可断开的备用端子线，先在全断电状态确认断芯为5V/PWR、GND/TX/RX完整且无短接，断端绝缘，核对PA9/TX→GPIO5、PA10/RX←GPIO4后，使用ESP原生USB供电/日志与底板原电源独立供电，GND仍共地。原USB-TTL不同时接底板UART。当前方案无需依赖开发板双电源隔离，原完整四芯线束的整车供电背景见下文；实际测量及UART实测尚待完成。

2026-11-14实物更新：用户确认底板与上层板各有一个四芯接口，经固定端子线相连；5V接到ESP32开发板5V/VIN，保留该线。用户提供X1局部图标注1=GND、2=TX、3=RX、4=+5V；下文X2脚号仅为旧原型资料，不能套用于X1。两板接口各自脚序、线束对应和ESP GPIO路由尚待核对；未确认开发板USB VBUS与5V/VIN供电隔离前，不安排底板供电同时接电脑USB。N16R8不能代替开发板准确板型或电源原理图。

STM32 PA9/TX→ESP32 UART RX，PA10/RX←ESP32 UART TX，GND共地，3.3V逻辑。用户任务文档ESP32-S3 UART1 TX=GPIO4、RX=GPIO5；在ESP板最终引脚确定后由ESP固件配置，STM32端固定PA9/PA10，115200/8N1。连接器5V是电源，不是UART逻辑电压；接线以实际两块板为准。

原型底板X2：1脚+5V、2脚USART1_TX（PA9）、3脚USART1_RX（PA10）、4脚GND，外壳焊脚也接GND。按器件脚号识别，不能按线色或插头正反面推断。若ESP仍采用GPIO4/TX、GPIO5/RX，则X2-2→GPIO5、X2-3←GPIO4、X2-4→GND；X2-1是否供电由ESP板电源方案决定，不能接ESP的3V3或UART脚。底板Type-C用于充电，不提供STM32 USB串口。

可直接复用 `App/Inc/robot_protocol.h`、`App/Src/robot_protocol.c`：仅依赖stdint/stddef/string，不依赖HAL。ESP构建把它们作为组件源及include目录，用 `RobotParser_Init/Feed/Expire` 解包、`RobotFrame_Encode` 封包。ISR/驱动只收字节，任务里解析、ROS发布和发送命令；单一任务拥有UART TX队列，避免交错两帧。不要复用原型motor.c的ROS短帧、comm.c中的H2L旧协议，或将ROS序列化字节直接发给STM32。左右速度和计数已统一车体前进为正，不再对左轮取反。

验证点：先查询06，INFO的protocol=1、firmware>=0x00010100；正常能收到81/83/84及ACK。只用USB-TTL时断开ESP TX，两个发送器不能同时驱动PA10。

## 2. micro-ROS消息映射

| ROS接口 | STM32来源/动作 | 转换与约定 |
| --- | --- | --- |
| 订阅 `/cmd_vel`，geometry_msgs/Twist | 09速度命令 | linear.x m/s×1000；angular.z rad/s×1000，四舍五入；x前/y左/z上，z正=逆时针；只支持平面运动 |
| 发布 `/odom`，nav_msgs/Odometry | 84 MOTION，20Hz | mm/mrad除1000；pose在odom系；twist在base_link系，vx、wz，其余0；child_frame_id=base_link |
| 发布 `/imu/data_raw`，sensor_msgs/Imu | 83，仅新鲜且校准后 | accel mg×9.80665/1000；gyro mrad/s÷1000；含重力；frame_id=imu_link |
| 发布 `/battery_state`，sensor_msgs/BatteryState | 81电池 | 有效mV÷1000；无效填NaN，不能把FFFF当65.535V；未测电流/温度/容量/SOC填NaN |
| 发布诊断，diagnostic_msgs/DiagnosticArray | 81故障/计数、83标志、82能力 | 报告ARM、超时、锁存、IMU回退；不能把查询ACK当运动正常 |
| 显式使能/停用服务 | 03 `[1,1/0]` | 等ACK，默认不自动ARM；可由ESP自定义服务暴露 |
| 急停/故障清除服务 | 04 / 03 `[2,A5]` | 清故障必须先消除原因并DISARM/停稳；不能自动循环清故障 |

输入先检查isfinite、支持的坐标轴及±0.8m/s、±6rad/s范围，越界应拒绝并报告，不能溢出强转int16。停止用零速度+DISARM。通过83的相对roll/pitch/yaw可显示姿态，但六轴yaw并非绝对航向；默认Imu的orientation_covariance[0]=-1，orientation置单位四元数，先仅发布角速度/加速度。协方差按实测估计，不能全部填0宣称无误差。IMU缺失时停止发布有效IMU数据并发诊断，里程计继续可用。

里程yaw四元数 `(x,y,z,w)=(0,0,sin(yaw/2),cos(yaw/2))`。由ESP或PC的一个节点独占发布odom→base_link TF，SLAM/定位发布map→odom；imu_link外参由URDF/静态TF描述。当前83轴已转换到车体方向，若发布frame_id=imu_link，应保证该frame的轴与配置一致，不能重复旋转。若在ROS中融合IMU/轮速，应先选STM32纯轮速模式，按滤波器配置处理观测相关性，避免把已融合里程与同一gyro作为独立量重复加权。

## 3. 时戳与新鲜度（必须落实在ESP）

STM32时间为u32上电ms；MOTION用控制采样时间，IMU用读取时间。ESP对连续帧展开49.7天回绕为64位，使用micro-ROS时间同步和本地单调时钟建立ROS时间映射。检测STM32重启（非正常回绕、INFO/连接状态变化）后丢弃旧会话/时钟映射，要求新的使能操作；不要把STM32 uptime直接当ROS epoch。

速度deadline不依赖ROS epoch：用最近收到的84时戳加ESP本地经过时间估计STM32当前毫秒。串口排队延迟会使估计偏旧，期限更早失效；超过200ms没有新84则停止发送运动，不能长期外推。实测/约束传输延迟，300ms为联调默认期限而不是网络时延指标。

推荐网关逻辑：

```text
启动/Agent断连/STM32重启：
    clear cached cmd_vel, gate = DISARMED, send 03 DISARM
    不自动ARM；等新的显式使能请求与新的cmd_vel
显式使能请求（电机停稳）：
    send 0A random_nonzero_session；等ACK
    send 03 ARM；等ACK；sequence = 0
新的cmd_vel回调：
    检查有限值、范围；只在Agent在线且有新鲜84时接受
    保存 v,w；deadline = estimated_stm32_now + 300ms
20Hz发送任务：
    若Agent不在线、时钟过期或缓存deadline已到：
        丢弃缓存；发送零速度和DISARM；进入DISARMED
    否则发09(session, sequence++, 原deadline, v,w)
    不在发送定时器中更新原deadline
非零ACK/故障/超时：停止运动、报告原因，不能自动清除再ARM
```

使用volatile、KEEP_LAST(depth=1)的速度订阅，避免重连重放历史运动。Twist不含时间戳，ESP只能保证从回调接收时刻起的本地期限；若还需要拒绝DDS传输前已陈旧的消息，上游采用带时戳的速度消息并检查时钟/消息年龄。ROS定时器重复发布同一个值仍被视作新消息，上游控制节点也必须有自身失联停车策略。

## 4. 不依赖ESP的STM32台架验证

```powershell
python tools/robot_cli.py --port COM6 info
python tools/robot_cli.py --port COM6 imu
python tools/robot_cli.py --port COM6 gateway-drive --v 50 --w 0 --seconds 2
python tools/robot_cli.py --hex gateway-drive --session 0x12345678 --deadline 1000 --v 100
```

gateway-drive使用随机会话、递增序号和新鲜84时钟，在本地按20Hz产生新测试指令，正常结束发零速度/DISARM/退出会话；它用于直连台架，不模拟DDS输入失联。实际micro-ROS必须采用上节固定原deadline策略。

验证点：相同09重发返回2且不续命；deadline过期/超过未来500ms返回2；错session返回3；命令有效期到达后在下个控制周期关闭PWM并撤ARM。ESP拔线和Agent断连各自测试，停止后重连不自动运动。主机模拟已覆盖这些STM32路径，WiFi/Agent/WSL2实测仍须后续集成完成。
