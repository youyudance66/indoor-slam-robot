# STM32底板工程约定

当前开发目录是C:/Users/LLL/Desktop/ROS小车/mydesign；D:/FreeRTOS Worksapce/mydesign只保留迁移备份。后续命令显式使用新目录，避免在旧工程继续修改。

## 代码与硬件

- 当前只维护STM32F103C8T6/HAL底板；用户代码放App/Inc和App/Src，CubeMX生成代码在Core，ST库在Drivers。不要把业务代码移进厂商库。
- 以用户最新硬件说明和README为准：A=右轮，PWM PA6/TIM3_CH1；B=左轮，PWM PB0/TIM3_CH3；方向右PA4/PA3、左PA5/PA7；编码器右TIM2 PA0/PA1、左TIM4 PB6/PB7。
- STBY硬接3.3V，PB5不是使能线。不能重新套用历史PA8/PA11方案。几何参数/PID起始值不代表实车校准结果。
- 当前使用Keil5/ARM Compiler6.7，入口MDK-ARM/mydesign.uvprojx；Debug/Release/SelfTest三目标独立输出。STM32CubeIDE元数据仅作历史保留，不是构建依赖。
- Core内保留USER CODE集成；CubeMX再生选MDK-ARM V5，检查三个目标App分组和App/Inc头路径、main应用调用、TIM1/USART1/I2C2_EV/ER中断入口、64KB scatter与4KB栈。USART1优先级0、控制1、I2C2事件/错误2；IMU周期批量接收使用中断及持久缓冲区。不编译GCC启动/syscalls/sysmem；控制ISR不得引入阻塞串口、ADC轮询或I2C访问。
- 正常USART为二进制协议，自检ASCII/PWM接口不能和闭环同时运行。改协议时同步docs/PROTOCOL.md、CLI和相应测试。

## 维护入口

- `tools/workflow.ps1 -Action Doctor`：工具发现与结构检查。
- `tools/workflow.ps1 -Action Verify`：结构+C主机+Python测试。
- `tools/workflow.ps1 -Action Build -Configuration Debug`：单配置构建。
- `tools/workflow.ps1 -Action Release`：测试、三组固件构建、元数据/哈希验证、打包。
- `tools/install_skill.ps1`：安装仓库中的项目skill，不修改其他skill。
- 机器路径存tools/local.settings.json或ROBOT_*环境变量，不写死到受版本管理的脚本。

## 交付与版本管理

- build/、artifacts/、archive/、.reference/、MDK输出和本机设置不入Git；保持.uvprojx、ARM启动文件、.sct、.ioc受版本管理。历史CubeIDE元数据保留但不进Keil交付包。
- 修改App/Core/Drivers、IOC或编译配置后重建固件，不手改.build.json证据文件。包只带必要构建日志，不能夹带参考仓库、测试EXE或私有设置。
- main保存验证通过的版本；按feat/、fix/、chore/命名短期分支。不要自动推送到未配置的远程，不杜撰Git身份。
- 软件验证和实物验收分开报告。未连接硬件时不能宣称烧录、PID精度、波形或可靠性已通过。

复用工作流见skills/stm32-robot-base/SKILL.md；开发使用说明见docs/development/WORKFLOW.md。
