# PlatformIO 构建辅助脚本说明

本目录的 `platformio_link.py` 为 PlatformIO 调用外部工程源文件提供链接/路径辅助。输入、输出和触发方式见脚本注释及 `platformio.ini` 中的调用位置。

仅当工程目录布局或 PIO 构建目录策略变化时调整。修改后运行根目录 `pio run`，并检查生成文件没有落入源码目录。

应用分区由单 DAP 测试目标的 `custom_app_role` 选择，下板为 `lower`、上板为 `upper`，两者应用起点均为 `0x08010200`。上板同时插入 `AUT4` 与 `CUP1` 标记，配合自动升级入口。普通 PlatformIO 上传在构建脚本中拦截，统一使用 `./flash --profile <项目>`。改变分区或目标角色后应验证链接脚本、镜像角色及向量表。
