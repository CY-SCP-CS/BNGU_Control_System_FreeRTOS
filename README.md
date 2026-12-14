# BNGU FreeRTOS

全队共用 [BNGU_Control_System_FreeRTOS.uvprojx](MDK-ARM/BNGU_Control_System_FreeRTOS.uvprojx)。当前支持 STM32F407 哨兵工程。

## 第一次用 Keil

1. 克隆仓库，在 Keil MDK 5 打开上面的工程。安装 Arm Compiler 6 和 Keil STM32F4xx_DFP 设备包。本地验证环境使用 AC6 6.24 和 DFP 3.1.1。
2. 在 µVision 工具栏的 Target 下拉框选择当前板型。首次使用或切换配置后执行 Rebuild。
3. 核对窗口显示的 Target 和输出目录。日常使用 Keil 无需安装 Python 或 CMake，也无需运行生成脚本。

| Target | 板型 | 构建产物 |
|---|---|---|
| Sentry_Chassis | 哨兵底盘板 | MDK-ARM/Objects/Sentry_Chassis/ |
| Sentry_Gimbal | 哨兵云台板 | MDK-ARM/Objects/Sentry_Gimbal/ |

两块板共享文件树与源码。个人窗口布局、调试选项、构建产物均由 Git 忽略。请保留共享工程的 Target 名、板型宏和组顺序。切换板型只需选 Target 并执行 Rebuild。

## 配置由谁维护

- Keil Target 和 CMake 预设负责选择车型和板型。编译时必须提供 `CURRENT_ROBOT` 和 `CURRENT_BOARD`。漏配或拼错时，先检查所选 Target 的 C/C++ Define 或 CMake 预设。
- [project_cfg.h](Self_core/project_cfg.h) 只定义编号并检查所选目标。车型和板型分别从 0 编号。哨兵为 0，底盘为 0，云台为 1。板型编号是位掩码的位索引。
- 旧脚本若写死 `CURRENT_ROBOT=2`，请改用 `CURRENT_ROBOT=ROBOT_SENTRY`。共享工程和 CMake 预设已使用宏名。
- [app_vehicle_config.h](Self_core/App/Config/app_vehicle_config.h) 按车型加载配置。哨兵的板级参数和 IMU 默认值在 [sentry_board_config.h](Self_core/App/Vehicles/Sentry/Config/sentry_board_config.h)。新增车型还需接入自身配置、装配和构建清单。

## 日志和 UI 选项

默认使用文本日志并关闭 UI。日志与 UI 各自维护默认值。旧的 `project_local.h` 已停止加载。

| 配置文件 | 选项 | 取值 |
|---|---|---|
| [app_log_config.h](Self_core/App/Modules/log/app_log_config.h) | APP_LOG_VOFA | 0 文本，1 VOFA |
| 同上 | APP_LOG_MIN_LEVEL | 1 信息，2 告警，3 错误 |
| 同上 | APP_LOG_MEMORY_DETAIL | 0 启动时打印详细栈表，1 每次摘要都打印 |
| [app_ui_config.h](Self_core/App/Modules/ui/app_ui_config.h) | APP_UI_MODE | 0 关闭，1 裁判数据，2 演示数据。仅底盘可启用 |

Keil 临时调试可在当前 Target 的 C/C++ Define 中追加所需宏，修改后 Rebuild。此操作会改动共享工程文件，提交前请撤销个人调试项。使用 CMake 时可直接选相应的日志或 UI 预设。

从旧版迁移时请关闭 *.local.uvprojx，改为打开唯一的共享工程。其他队员电脑上的旧副本由本人确认没有独有设置后再移出工程目录。

## 可选的 CMake 与自动检查

维护构建清单和运行自动测试时，准备 PowerShell、Python 3.10+、MinGW GCC、CMake、Ninja 和 Arm GNU 工具链。主机回归使用 MinGW GCC，固件构建使用 arm-none-eabi-gcc。推荐使用带板型名称的预设。兼容预设 `Debug` 和 `Release` 保持原有哨兵云台配置。首次在空构建目录中绕过预设时，需同时指定 `APP_BOARD` 和 `APP_ROBOT`。

~~~powershell
python tools/check_project.py --host-only
cmake --preset CHASSIS_TEXT
cmake --build --preset CHASSIS_TEXT
~~~

## 从哪里开始改

- 驱动和数学库分别放在 Self_core/Drv 和 Self_core/Lib。
- 周期调度在 Self_core/App/Runtime，线程清单在 App/Config/app_task_list.def，服务创建与回滚在 App/Assembly/app_rtos_setup.c。
- 公共值类型在 App/Contracts，模块实现放在 App/Modules。模块内部头只供本模块和装配层使用。
- 车型装配从 App/CMakeLists.txt 和 App/Config/app_vehicle_config.h 进入。底盘数学、任务和端口分别维护在 Vehicles/Sentry/Chassis。
- 新增普通算法优先放进所属模块，只有需要独立调度或阻塞等待时再新增任务。任务编号按清单顺序固定，新增项追加到末尾。

## 提交前

主机检查覆盖架构、共享 Keil 工程结构、运行时和各模块回归。完整检查使用 python tools/check_project.py，额外构建六个预设和一个教学配置。GitHub 工作流只跑主机检查，固件和实车验证需分别记录。

[协作与评审](CONTRIBUTING.md) · [验证清单](docs/VALIDATION.md) · [架构指南](docs/FREERTOS_ARCHITECTURE_GUIDE.md)
