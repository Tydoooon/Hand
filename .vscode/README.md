# VS Code 工程配置

## 使用按钮

1. 在 VS Code 中打开包含 `CMakePresets.json` 的工程根目录。
2. 点击 Configure 或 Build。两个按钮直接调用 CMake，使用 `Debug` 预设，不需要启用 CMake Tools 或先选择预设。
3. `Ctrl+Shift+B` 默认执行 Build；Build 会先 Configure。DAP-Link Flash、StLink Flash 和 F5 调试也会先构建，构建失败时不会继续。
4. 命令和结果显示在任务终端中。

按钮统一使用 `build/Debug/`。原工程命名的 ELF 仍然保留，CMake 还会在每次默认构建时更新同一固件的通用副本 `build/Debug/firmware.elf`，供烧录和调试使用。工程改名不会影响这个入口。

## 移动目录或修改工程名

移动时保留本工程的 `CMakeLists.txt`、`CMakePresets.json` 和 `.vscode/`，不携带 `build/` 和 `.cache/`，在新位置点击 Build 即可。若已复制旧构建缓存，需先移除旧 `build/` 再重新构建；不要手工修改生成的 `CMakeCache.txt` 或 `compile_commands.json`。

实际修改工程名时，仍应更新 `CMakeLists.txt` 和 CubeMX 自身的工程名称；`.vscode` 无需同步填写名称。仅修改文件夹名时，固件原名仍由 CMake 目标决定。

## 自动跟随工程的信息

- 头文件目录、宏和编译参数：C/C++ 扩展读取 `build/Debug/compile_commands.json`。首次 Configure 后即可生成；修改 `CMakeLists.txt` 后重新 Configure 即可同步。
- 烧录和调试：读取通用副本 `firmware.elf`，由 CMake 从实际可执行目标生成，无需猜测工程名称。
- CubeMX：`open-cubemx.ps1` 查找根目录的 `.ioc`；唯一文件直接打开，多个文件在任务终端选择。可运行 `powershell -NoProfile -ExecutionPolicy Bypass -File .vscode/open-cubemx.ps1 -ResolveOnly` 只查看找到的文件。

工作区也设置了默认编译数据库路径。Keil Assistant 自动添加和切换的配置会继承此路径，其生成的头文件路径无需手工维护。

## 本机环境

安装推荐扩展，并确保 `cmake`、`ninja`、`arm-none-eabi-gcc`、`arm-none-eabi-gdb` 和 `openocd` 在 `PATH` 中。Windows 需将 `.ioc` 关联到 STM32CubeMX。工具安装路径放在本机环境变量或 VS Code 用户设置中。

当前仍使用 STM32F4 的 OpenOCD 配置，烧录支持 CMSIS-DAP 和 ST-Link，调试使用 CMSIS-DAP。芯片、启动文件、链接脚本和工具链参数未变更。
