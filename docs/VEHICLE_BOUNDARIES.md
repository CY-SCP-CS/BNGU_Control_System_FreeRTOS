# 哨兵板型与接口边界

当前工程只提供 Sentry（哨兵），云台板与底盘板分别生成独立固件。重装、导航的控制实现、配置、任务入口、预设与专用手柄驱动已移除，后续由队友自行移植。

```text
App/
  Vehicles/Sentry/
    Config/       哨兵周期、输入时效、机械参数与板级能力
    Contracts/    哨兵控制输入、输出与电机角色
    Chassis/      双舵轮算法、底盘任务、提示灯端口
      internal/   单一任务私有头 app_task_chassis.h
    Gimbal/       云台算法、云台任务、提示灯端口
      internal/   单一任务私有头 app_task_gimbal.h
      Shoot/      发射算法与任务
  Modules/        公共通信、输入采样、健康、日志、遥测和可选 UI
  Assembly/       线程、通信对象与外设装配
  Runtime/        公共调度支持
  Contracts/      公共值类型及数据时效工具
```

| 板型 | 控制任务 | 输入与周期 |
|---|---|---|
| Chassis | Start_ctrl_chas_Task | CAN 指令与轮反馈；1 ms |
| Gimbal | Start_ctrl_gim_Task、Start_ctrl_shoot_Task | DBUS、IMU、CAN；云台 1 ms、发射 5 ms |

公共 CAN、健康、日志等服务复用实现。裁判服务在底盘板启用；DBUS、IMU 在云台板启用。控制环各由一个任务写入，板间通过 CAN 与值类型快照传递数据。

## 头文件与实现分工

- 对外算法接口留在 app_sentry_chassis.h、app_sentry_gimbal.h、app_sentry_shoot.h；公共服务各自维护公开头。
- 云台任务入口和提示灯端口接口合并到 internal/app_task_gimbal.h；底盘同类接口合并到 internal/app_task_chassis.h。这些接口只供装配层及本模块协作，CMake 私有包含目录限制其传播。
- 云台命令合并仅由 app_task_gimbal.c 调用，已移入该文件并设为 static，不再单独设头文件。
- 任务负责输入组织、周期等待和结果提交；算法负责计算；端口负责硬件提示。端口实现继续独立，私有头不引入 HAL 或通信队列类型。

## 公共能力与装配

App/Config 只集中任务表、系统调度参数和能力装配查询；哨兵控制参数属于 Vehicles/Sentry/Config。
公共 CAN 命令、帧、消息与新版双层协议编解码保留在 Modules/can。它们可被其他车型复用，不能因最先由哨兵使用而归入哨兵目录。裁判协议、电机、IMU 等公共驱动同样保留。
可选裁判 UI 的公共图元实现统一命名为 app_ui_widgets，消除旧车型名称。

MX_FREERTOS_Init() 调用 app_rtos_create_tasks()；Assembly/app_rtos_setup.c 创建通信对象和线程，失败时回滚；app_rtos_board.c 负责板级初始化、外设启动与算法绑定。

后续接入其他车型时，在 Vehicles 下新建同级车型目录，内部区分 Chassis/Gimbal，增加明确的能力配置和装配入口。通过公共协议及驱动复用基础能力，不包含哨兵任务私有头或访问哨兵控制状态。

## 构建与验证

保留 GIMBAL_TEXT/VOFA、CHASSIS_TEXT/VOFA、CHASSIS_UI_REFEREE/DEMO；另以 EXAMPLES_TEXT 构建目录验证 APP_RTOS_ENABLE_EXAMPLES=ON。
tests/host/run_tests.ps1 运行完整主机回归；tests/architecture/test_vehicle_builds.py 检查编译清单中的板型隔离；tools/check_dependencies.py 检查层级、私有接口与循环依赖。
新版协议及联调边界见 [CORE_CAN_ADAPTATION.md](CORE_CAN_ADAPTATION.md)。
