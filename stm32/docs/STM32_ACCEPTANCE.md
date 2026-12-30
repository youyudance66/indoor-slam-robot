# STM32需求覆盖与实物验收

日期2026-10-23。用户最新接线/架构优先于《目的.docx》的旧PWM、使能脚及TCP透传描述。软件交付范围为底盘必需项及用户选定的MPU6050六轴IMU；ESP32/ROS 2通过固定接口接入。硬件复核依据见HARDWARE_RECHECK.md。

| 需求 | 软件实现/入口 | 实物验证点 |
| --- | --- | --- |
| 72MHz/HSE8MHz、SWD | IOC、Core/SystemClock_Config | HSE与时钟测量，ST-Link下载校验 |
| TB6612双PWM/方向/停车 | TIM3 20kHz，robot_app/board_test | 架空测PA6/PB0占空比、方向四脚、换向中性周期；STBY硬接高，仅软件停车 |
| 双编码器四倍频 | TIM2/TIM4；robot_core | A右B左、符号、1400CPR、回绕；实车校准 |
| USART1/环形缓冲/日志 | byte_ring/robot_protocol/robot_app | 115200、正常二进制；SelfTest Hello World |
| 10ms双PID/限速/差速 | robot_pid/robot_core | 记录速度阶跃，按轮独立调PID |
| x/y/yaw里程与twist | robot_core；81/84 | 直线与多圈旋转对照实测，校正轮径/轮距 |
| 电池/低压/堵转/异常停车 | robot_core/robot_app | 万用表校电压，限流电源测低压/堵转，保护锁存及恢复 |
| 500ms超时、急停、看门狗 | core与HAL适配 | 断串口、主循环阻塞，运动中急停；暂停CPU不是停车 |
| MPU6050六轴 | robot_mpu/robot_imu；PB10/PB11 | 7位地址0x68/0x69、WHO=0x68、100Hz、±2g/±500dps、静止2秒校准、轴/温度 |
| 状态灯与充电指示 | 应用控制红PB13/蓝PB14；绿为硬件STAT | 无锁存故障蓝、故障红；ARM读协议，不能用绿灯判断ARM |
| 互补姿态、融合里程 | 08选择；83/84回传 | roll/pitch方向、逆时针gyro_z正；拔IMU回退，重新校准；评估漂移 |
| ESP32 micro-ROS接入 | 09/0A，ESP32_MICROROS.md | ESP/Agent/WSL2断连、重启、重连不复动；ROS单位/TF/时间 |

软件证据见BUILD_REPORT：C真实模块主机测试、Python编解码/发布测试及Debug/Release/SelfTest ARM编译。它们不能替代实物验收。当前没有目标板/ST-Link实测记录；以下栏留作实车填写，**空白不代表通过**。

| 验收指标 | 方法与记录内容 | 实测结果 |
| --- | --- | --- |
| 稳态误差<5% | 多电压/负载，50/100/200mm/s逐级；参考独立距离/时间测量，记录目标/实际/电流 | 未测 |
| 1秒阶跃响应 | 明确阶跃幅度、稳定误差带、加速度斜坡；保存速度曲线，0→0.8m/s斜坡本身1秒 | 未测 |
| 最大速度0.8m/s | 完成PID和机械验证后安全场地递增，监视电流/温升/打滑 | 未测 |
| 断连/急停停车时延 | 逻辑分析仪记录最后有效帧、截止时刻、PWM；网关期限≤500ms，另加一个10ms控制周期 | 未测 |
| 连续30分钟安全 | 正反转/不同速度/遥测，同时记录故障计数、复位、温升、电池最低电压 | 未测 |
| 通信指标 | UART理论带宽已核算；ESP WiFi→WSL2端到端时延/1小时无断连由后续系统集成测试 | 未测 |

PID参数/轮径/轮距、IMU轴映射写robot_config.h；RAM PID与融合模式复位即恢复，不自动擦写Flash。实车记录建议放本机build/bench/，定型参数及结论进入版本管理。原始参考仓库不作为编译依赖，也不随固件包交付。
