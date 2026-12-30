# 脚本与skill使用说明

所有示例在工程根目录的PowerShell运行。无需管理员权限。脚本不会自动安装编译器、改硬件或烧录。

## 1. 工具发现

```powershell
.\tools\workflow.ps1 -Action Doctor
```

需要Keil5（本机MDK5.24a）、ARM Compiler6.7、STM32F1xx_DFP（本机2.2.0）、主机GCC、Python3.10+。构建不需要STM32CubeIDE。优先使用显式参数，再读tools/local.settings.json、ROBOT_*环境变量和系统发现结果；Keil支持注册表查找，Python会验证版本。机器设置示例：

```powershell
Copy-Item tools/local.settings.example.json tools/local.settings.json
# 编辑keilPath、compiler、python后重新Doctor
```

本机已填入可用路径，换电脑后修改本机文件即可。它不入Git和发布包。可覆盖参数：`-KeilPath 'Keil安装根目录' -Compiler 'gcc.exe路径' -Python 'python.exe路径'`。环境变量为ROBOT_KEIL、ROBOT_HOST_CC、ROBOT_PYTHON。

pyserial只用于真实串口，可在所选Python环境安装：`python -m pip install pyserial`。离线HEX生成、C测试和Python协议测试均可不装它。

## 2. 日常修改与再生成检查

```powershell
.\tools\workflow.ps1 -Action Verify
.\tools\workflow.ps1 -Action Build -Configuration Debug
python tools/project_check.py check
```

Verify检查Debug/Release/SelfTest三套Keil目标、全部源文件/头路径、器件宏、C8 scatter及关键IOC引脚/定时器，再编译执行五组C测试和全部Python测试。主机EXE在build/host-tests，日志在build/logs/host-tests.log；测试不会连接串口。

CubeMX再生成后运行check，再实际构建。check能发现App源路径/头路径丢失、用户模块重复放回Core及main应用调用缺失；它不能代替编译或示波器验证。若有意更换硬件，应同步更新IOC、适配层、检查规则和文档。

## 3. 发布与产物检查

```powershell
.\tools\workflow.ps1 -Action Release
# 若三组固件已和当前源码一致，只重新打包：
.\tools\workflow.ps1 -Action Package
python tools/project_check.py artifacts
```

Release依次执行Verify、SelfTest、Release、Debug，最后校验并打包。Keil三个目标各自独立输出，修改某一目标不改变另一个目标宏。脚本每次使用uVision的-r重编译，要求0 Error(s)、0 Warning(s)，并对AXF反汇编检查无半主机BKPT/HLT/SVC陷阱；不执行烧录。

每组固件导出AXF/HEX/BIN及build.json，记录App/Core/Drivers、.uvprojx、ARM启动、.sct和IOC的源码指纹、实际Code/RO/RW/ZI容量、产物SHA256、文本日志哈希。输入在构建期间变化时拒绝生成有效证据；后续修改头文件、删/移源文件或编译选项会使已有固件stale。Package不会自动重建，需再次Release。GUI Rebuild可编译调试，但不替代脚本的发布证据。哈希用于一致性检查，不是数字签名。

产物：

- `artifacts/firmware/mydesign-{debug,release,debug-selftest}.{axf,hex,bin,build.json}`
- `artifacts/packages/mydesign-stm32-base.zip`及`.zip.sha256`
- 包内`mydesign/PACKAGE_SHA256SUMS.txt`，逐文件校验已执行
- `build/logs/build-*.log`，以及host-tests.log

发布包包含 Keil 工程所需的源码与配置、固件和文本构建日志。个人 IDE 设置、探针配置和临时编译文件不会打包。Keil 配置见[构建说明](KEIL5_MIGRATION.md)。

## 4. 安装与使用skill

skill源文件在[SKILL.md](../../skills/stm32-robot-base/SKILL.md)，安装脚本只操作该skill：

```powershell
.\tools\install_skill.ps1 -WhatIf
.\tools\install_skill.ps1
# 源skill更新后，先备份已安装版本再更新：
.\tools\install_skill.ps1 -Force
```

默认安装到`$CODEX_HOME/skills/stm32-robot-base`；CODEX_HOME未设置时为`~/.codex/skills/stm32-robot-base`。重复安装相同版本会直接提示已是当前版本；不同版本需-Force，旧版ZIP保存在archive/skills。可用-DestinationRoot指定另一个skill根目录。

安装后在支持的会话中调用 `$stm32-robot-base`，例如“使用 $stm32-robot-base 检查CubeMX再生后的工程并构建Debug”。当前会话的技能目录可能需要新会话才能刷新发现；文件已可直接使用。

安装版提供转调入口，不绑定本机工程绝对路径：

```powershell
& "$env:USERPROFILE/.codex/skills/stm32-robot-base/scripts/project.ps1" `
    -ProjectRoot '你的工程绝对路径' -Action Verify
```

skill只存本项目非显而易见的约定和流程，协议与联调细节继续由工程docs维护，避免多份副本漂移。官方skill格式验证器需要PyYAML；这是开发该skill时的额外校验依赖，不是固件工作流的运行依赖。

## 5. 串口联调

```powershell
python tools/robot_cli.py --hex drive --v 100 --w 0
python tools/robot_cli.py --port COM6 info
python tools/robot_cli.py --port COM6 monitor --seconds 10
python tools/robot_cli.py --port COM6 imu
python tools/robot_cli.py --port COM6 gateway-drive --v 50 --seconds 2
```

电机通电前按[BRINGUP](../BRINGUP.md)架空检查编码器符号和电压。Release成功只证明软件构建/主机测试/包一致性，不证明实车已经通过精度和可靠性指标。

IMU、融合及网关命令见[通信协议](../PROTOCOL.md)和[ESP32 网关接口](../ESP32_MICROROS.md)。STM32 控制中断中不得执行 ROS 或 I2C 事务。缺少 IMU 或数据失效时回退轮速里程；启用融合前先核对安装轴和零偏。
