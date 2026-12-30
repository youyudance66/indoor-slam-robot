---
name: stm32-robot-base
description: Use when maintaining the mydesign STM32F103C8T6 robot base, changing its HAL firmware, checking CubeMX regeneration, building in Keil5, or preparing UART bench tests and firmware packages.
---

# STM32 双轮底板开发

适用于带有 `App/`、`Core/`、`MDK-ARM/mydesign.uvprojx` 和 `tools/workflow.ps1` 的本项目。先定位用户指定的工程根目录，读取其 AGENTS.md 和 README；接线、参数、协议以当前工程及用户最新说明为准。当前入口为Keil5，旧CubeIDE元数据只作历史保留；不要按旧路径继续开发。本skill不预设ESP32/ROS开发任务。

## 开发入口

在工程根目录运行：

```powershell
.\tools\workflow.ps1 -Action Doctor   # 发现Keil5/Compiler6/Python/GCC并核对工程结构
.\tools\workflow.ps1 -Action Verify   # 结构检查及C/Python主机测试
.\tools\workflow.ps1 -Action Build -Configuration Debug
.\tools\workflow.ps1 -Action Release  # 测试→三个Keil目标→校验→打包
```

安装后的skill也可从任意目录驱动工程，运行本skill的 `scripts/project.ps1 -ProjectRoot '工程绝对路径' -Action Verify`。该脚本只转调工程自己的维护脚本，不复制另一套构建逻辑。

环境检查失败时，查看工程 `tools/local.settings.example.json`，在 `tools/local.settings.json` 配置 `keilPath/compiler/python`，或使用 `-KeilPath/-Compiler/-Python` 及 `ROBOT_KEIL/ROBOT_HOST_CC/ROBOT_PYTHON`。Keil目标选择ARM Compiler6.7和STM32F1xx_DFP，不能仅因IDE名叫Keil5就改用Compiler5。本机配置不提交、不进入交付包。串口实测才需要pyserial，构建和离线协议测试不需要它。

## 代码边界与再生成

- `App/Inc`、`App/Src`：用户配置、PID、运动学、协议、HAL适配及自检。
- `Core/`：CubeMX生成代码、启动文件、时钟与中断入口；修改放USER CODE或用户文件。
- `Drivers/`：ST HAL/CMSIS。独立功能不应写进厂商库。
- CubeMX再生成选MDK-ARM V5，并先备份.uvprojx。随后运行 `python tools/project_check.py check`，Debug/Release/SelfTest均需含完整App分组及App/Inc，main保留RobotApp_Init/Poll；自检宏仅在SelfTest定义。检查会发现新App源未加入工程，不能只依赖IDE自动发现。
- Keil使用MDK-ARM下的ARM启动汇编和C8 scatter，Flash64KB/RAM20KB、栈4KB、堆512B。GCC启动/syscalls/sysmem不链接。keil_runtime禁用半主机，构建脚本对AXF反汇编检查陷阱，不能用占位空函数代替控制模块来压缩固件。
- 10ms控制ISR不做串口打印、ADC轮询或I2C事务。串口由正常应用独占；自检Board_Print/PWM接口不与控制应用并行调用。

## 本板容易混淆的约定

当前已确认原型：A=右、B=左；PWMA=PA6/TIM3_CH1，PWMB=PB0/TIM3_CH3。右方向PA4/PA3、左方向PA5/PA7。右编码器TIM2/PA0/PA1，左编码器TIM4/PB6/PB7；初值32768、TI12四倍频，CPR1400已包含×4。TIM1提供10ms节拍。

TB6612 STBY硬接3.3V，PB5不是软件使能。ARM/DISARM和急停通过PWM及方向停车。暂停CPU可能保留PWM，不能把调试暂停当停车。历史阶段1的PA8/PA11 PWM方案不适用于当前板。若用户改变板型，应先核对真实接线，再有意识更新校验规则和文档，不强套原型引脚。

USART1固定PA9/TX、PA10/RX，X2的1/2/3/4脚依次5V/TX/RX/GND。用户选定MPU6050，PB10/SCL、PB11/SDA，自动探测0x68/0x69、WHO=0x68。红PB13、蓝PB14低有效；绿灯连接充电STAT，不接PB12，不能用绿灯判断ARM。

参数/电池资料见工程 `docs/REFERENCE_NOTES.md`；烧录、架空校准、PID/几何标定和保护实测见 `docs/BRINGUP.md`；载荷字段及黄金帧见 `docs/PROTOCOL.md`。正常固件是AA55二进制协议，Hello World仅在独立selftest固件中直接输出ASCII。

## 发布与结果报告

`artifacts/firmware/*.build.json`记录源码/Keil工程/scatter/启动文件指纹、构建日志及AXF/HEX/BIN哈希。修改输入后旧固件即失效；执行Release重建，不手工改证据文件来通过打包。直接Package只校验并打包。GUI Rebuild不生成发布证据，交付使用脚本。

验证交付路径 `artifacts/packages/`，文本日志在 `build/logs/`。包包含Keil工程、App/Core/Drivers、指南、skill和测试工具；排除archive、参考仓库、私有设置、uVision原始HTML/许可信息、旧GCC固件及测试EXE。保留历史工程，不因整理目录删除备份。

报告分别列出实际执行的主机测试/ARM构建和实物验收。电机模型测试不能证明真实PID误差、波形、急停时延或30分钟可靠性。对接后续上位机时沿用当前协议v1，不能直接把原型旧ROS载荷接入。
