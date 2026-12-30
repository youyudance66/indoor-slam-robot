# 工程规范与可复用工作流计划

目标：保留已验证的STM32行为，分离CubeMX生成代码和用户代码，提供可重复测试/构建/打包及本地skill。

设计：Core/和Drivers/保持工具链约定；自定义代码移到App/Inc、App/Src；tests/host、tests/python存测试源码；build/存本机输出，artifacts/firmware和artifacts/packages存交付；旧工程集中archive/。CubeIDE仍在根目录导入。

约束：不修改电机接线、协议或控制行为；不烧录；不改变全局Git设置；不删除历史文件；不自动推送远程。当前用户已同意初始化本地Git。

- [x] 建立main基线与chore/engineering-workflow分支。
- [x] 移动应用/测试源码及历史文件，同步.cproject、测试与文档路径。
- [x] 增加环境诊断、项目结构/固件检查、统一发布入口与skill安装脚本。
- [x] 测试陈旧固件、篡改产物、应用构建路径缺失和发布包隔离；先确认旧打包不能拒绝陈旧固件。
- [x] 编写一个项目专用skill，仓库留源、安装到用户skills目录，验证格式与实际使用入口。
- [x] 完整主机测试及三组ARM构建，打包并校验内容；记录结果后提交本地分支。

验证命令：tools/workflow.ps1 -Action Doctor/Verify/Release；tools/project_check.py check；Python unittest test_project_tools.py；skill-creator quick_validate.py。
