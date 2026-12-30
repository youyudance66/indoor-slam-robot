# Keil MDK 构建配置

使用 Keil µVision 打开 [`MDK-ARM/mydesign.uvprojx`](../../MDK-ARM/mydesign.uvprojx)。工程使用 ARM Compiler 6.7 和 STM32F1 器件包，Debug、Release、SelfTest 三个目标各自输出固件。STM32F103C8 的链接范围为 64 KiB Flash 与 20 KiB RAM，启动汇编配置 4 KiB 栈和 512 B 堆。

Keil 编译 `App/`、`Core/`、`Drivers/` 及 MDK 启动文件。`Core/Startup` 中的 GCC 启动文件、`syscalls.c` 和 `sysmem.c` 不参与 Keil 构建；Arm C 运行库禁用半主机。CubeMX 仅用于编辑外设配置，重新生成时将工具链设为 **MDK-ARM V5**，并检查应用分组、头文件目录、中断入口和链接脚本。

在 `stm32/` 目录执行 `./tools/workflow.ps1 -Action Doctor` 检查工具链，执行 `./tools/workflow.ps1 -Action Build -Configuration Debug` 构建。构建脚本导出 AXF、HEX 与 BIN，并检查容量和半主机指令。完整测试、构建与打包命令见[开发工作流](WORKFLOW.md)。
