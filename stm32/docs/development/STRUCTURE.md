# 目录与分支规范

## 1. 当前目录

```text
mydesign/
├─ MDK-ARM/mydesign.uvprojx                       Keil5入口，三个编译目标
├─ MDK-ARM/startup_stm32f103xb.s、STM32F103C8.sct  ARM启动和C8链接布局
├─ mydesign.ioc                                  CubeMX配置，可选再生MDK-ARM
├─ .project/.cproject/.settings/、*.ld             历史CubeIDE/GCC资料，不用于Keil
├─ App/
│  ├─ Inc/                                      用户配置和公共接口
│  └─ Src/                                      控制、协议、HAL适配、自检
├─ Core/Inc、Core/Src、Core/Startup                生成代码与启动文件
├─ Drivers/                                      ST HAL/CMSIS及其许可证
├─ tests/host/                                   C测试和模拟HAL
├─ tests/python/                                 CLI及发布工具测试
├─ tools/                                        脚本、串口CLI、本机配置示例
├─ skills/stm32-robot-base/                       可复用skill源码
├─ docs/                                         协议、联调、参考依据
│  └─ development/                               工程维护规范
├─ build/                                        日志、主机EXE、缓存（忽略）
├─ artifacts/firmware/                           AXF/HEX/BIN、构建证据（忽略）
├─ artifacts/packages/                           ZIP及SHA256（忽略）
└─ archive/                                      原工程和历次交付（忽略）
```

当前目录为桌面ROS小车/mydesign，Keil入口是MDK-ARM/mydesign.uvprojx；MDK-ARM/Objects-<目标名>及Listings-<目标名>为忽略的编译输出。根目录Debug/Release、.build-workspace、.ioc-check为旧CubeIDE输出，保留但不再使用。原D盘目录保留迁移时备份，不再作为开发位置。

## 2. 边界

App不由CubeMX生成；外设初始化和中断入口在Core，用户功能在App。三个Keil目标均纳入完整App分组及App/Inc；移动/新增源文件时同步.uvprojx，不能依赖IDE自动发现。MDK启动文件编译一次，GCC的Core/Startup及syscalls/sysmem不参与编译。

测试源码与测试EXE分离；工具使用tools/build.ps1、test.ps1、robot_cli.py等稳定入口。1.1.0新增robot_mpu/robot_imu及协议扩展，维持原有帧兼容与已确认硬件引脚。

## 3. 历史归档映射

| 原位置 | 新位置 |
| --- | --- |
| original_project_backup.zip | archive/original/ |
| mydesign_stm32f103c8_hal.zip、backups/stage1_completed.zip | archive/stage1/ |
| docs/STAGE1_*.md | archive/stage1/ |
| mydesign_stm32_base_v2.zip | archive/stm32-v2/ |
| FreeRTOS/、Core/Inc/FreeRTOSConfig.h | archive/legacy/ |
| 根目录旧构建日志 | build/logs/legacy/ |
| artifacts根目录的固件 | artifacts/firmware/ |
| tests根目录的旧EXE | build/legacy-host-tests/ |

历史资料保留在本机，也可通过Git基线查看。它们不进入当前发布包。空的旧目录无需为整理而删除。

## 4. Git分支与提交

本地Git已建立；main初始基线保存整理前的完整底板软件，工程化改动在chore/engineering-workflow执行。验证完成后以fast-forward合入main，保留该工作分支作记录。没有创建或推送远程仓库。

后续采用轻量分支：main保持可构建，feat/<topic>新增功能、fix/<topic>修复、chore/<topic>维护。暂不增加无人维护的develop分支。建议流程：

```powershell
git switch main
git switch -c feat/imu-driver
# 修改、Verify；交付前Release
git add App Core docs tests tools
git commit -m "feat: improve MPU6050 sampling"
git switch main
git merge --ff-only feat/imu-driver
```

示例分支只在实际开始对应任务时创建。已有分歧时检查差异再决定如何集成，不使用强制重置。固件和ZIP通过artifacts交付，Git主要跟踪源码、脚本和必要元数据；如需发布历史，可另建明确版本标签。
