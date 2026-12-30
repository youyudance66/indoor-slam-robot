# Keil5迁移记录与实施步骤

日期：2026-10-25。用户要求将工程迁移至桌面ROS小车/mydesign，并参考TspRosCar的MDK-ARM工程，后续使用Keil5。

## 方案

新目录保留App/Core/Drivers和全部Git历史，以MDK-ARM/mydesign.uvprojx作为入口。参考原型的STM32F103C8器件配置、ARM启动文件和Flash布局，采用本机已安装的ARM Compiler 6.7，使用现有HAL与业务代码。Debug、Release、SelfTest各自独立输出，分别定义正常应用和自检宏。Flash64KB、RAM20KB，启动栈4KB、堆512B；不编译GCC的syscalls/sysmem或GCC启动汇编。协议和引脚不变。

CubeMX仅作可选配置工具，IOC改为MDK-ARM；根目录CubeIDE元数据保留作历史资料，Keil构建不读取它们。构建、校验、打包、skill和文档同步改用Keil，固件输出AXF/HEX/BIN。机器路径仍由本机设置或环境变量提供。

## 实施与验收

- [x] 复制并SHA256逐文件核验1624个文件，保留原目录为备份；清单见本机build/migration-sha256-20261025.json。
- [x] 生成三个独立Keil目标、C8 scatter文件及ARM启动文件，检查源文件和宏完整性。
- [x] 转换构建/Doctor/发布证据和打包脚本，测试配置遗漏、stale构建、篡改二进制和私有文件排除。
- [x] 更新README、烧录指南、工程约定与skill，并验证安装版Doctor入口；旧skill已备份。
- [x] 在新目录运行五组C、16项Python测试及三个Keil重编译，0错误0警告；生成并核验交付包，实际容量见BUILD_REPORT。
- [x] 将交付包解压到全新目录，不复制私有设置或输出缓存，直接调用uVision重编译Debug通过；证明输出目录和源文件无需手工补齐。

编译入口：Keil5打开MDK-ARM/mydesign.uvprojx，或运行tools/workflow.ps1。使用完整Arm C库，keil_runtime禁用半主机和命令行参数获取；真实AXF反汇编检查无半主机陷阱。未修改现有控制、协议和MPU寄存器逻辑，未修改ST厂商库。

旧路径D:/FreeRTOS Worksapce/mydesign保持迁移时内容，不继续开发；当前开发位置为C:/Users/LLL/Desktop/ROS小车/mydesign。自动审批拦截了递归删除旧工程的步骤，因此采用保留备份方式。没有删除或修改参考开源工程，也不覆盖其Keil工程。软件构建通过不代表已完成ST-Link烧录或实物验收。
