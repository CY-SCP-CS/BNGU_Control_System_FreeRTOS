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

## 公共服务私有头整合

DBUS、裁判和日志各保留一个 app_task_*_internal.h，集中声明任务入口、生命周期和端口协作接口；对外快照或日志服务仍由各自公共头提供。
IMU 的 io.h 并入 internal.h，保留独立的 app_task_imu_port.h 作为板级采样中断触发契约；该头只依赖 stdint.h。
设备驱动头仅由端口实现包含，公共头及 DBUS／裁判／日志私有头不传播 HAL 类型。任务、纯算法、端口实现继续分开，队列、互斥量和设备实例仍为所属 .c 的 static 变量。
internal/ 是编译可见性边界；无需按每个私有职责继续拆头，也不要求每个任务具有同样数量的文件。

## 控制数据与单位归属

通用单位转换与数值量化归 Lib/Lib_math，电机数据和限幅、功率计数据归 Drv；Lib 不包含 App 或设备类型。
底盘、云台、发射独用的旧尺度类型留在各自算法 .c。三者共用的最小电机／功率尺度转换及底盘整数命令归 Vehicles/Sentry/internal/sentry_control_internal.h，不再保存第二套完整输入／输出模型。
反馈转换只处理机构所用电机数组或功率值，调用 Lib 换算并复用 Drv 类型。旧算法 PID 参数、协议电流 raw 单位和时效门控保留。
原 Modules/control_support 已移除；不再维护电机参数副本或跨模块私有头白名单。同一车型可共享车型根 internal，跨车型访问仍由依赖检查拒绝。

## CAN 文件组织

公共目录只保留三组实现：app_core_protocol.c/.h（完整公共 CAN1 编解码）、app_vehicle_can.c/.h（总线分发及车型 CAN2 接口）、app_task_can.c/.h 与 app_task_can_port.c（服务及硬件适配）。
帧、命令、协议状态与输出消息统一放在 app_can_data.h。任务入口、生命周期及硬件端口协作接口统一在 internal/app_task_can_internal.h；该头不引入 HAL。
底盘、云台命令解码器为 app_core_protocol.c 内的 static 小函数；输出过期处理为 app_task_can.c 内的 static 函数。不保留转发头或只供一个实现文件使用的接口文件。

## CAN 与反馈契约

公共 Modules/can 的 app_core_protocol.c 实现 CAN1 控制、状态、裁判及姿态报文编解码，不包含车型、板型或设备角色；它可以在不链接任何车型实现时独立使用。app_vehicle_can.c 仅负责总线分发和按板级能力选择接收／发送类别。
哨兵 Communication/app_sentry_can.c 只实现 app_vehicle_can2_decode/encode：CAN2 设备 ID、机构槽位、电流帧组合。DJI 与功率计解析、电流字节构帧复用 Drv；不包含 CAN1 ID、公共核心协议分发或定点编解码。
公共原生 IMU 读请求／响应仍按配置支持 CAN1 或 CAN2，该通用设备格式不归哨兵。
app_can_data.h 仍集中帧、消息及核心协议状态值类型；app_feedback_data.h 使用中性容量 APP_MOTOR_FEEDBACK_CAPACITY，不包含车型角色或协议函数声明。车型私有头对所需槽位数做编译期检查。
服务按本板能力创建通信对象；禁用服务不分配队列或锁，失败回滚仍允许空句柄。新增驱动依赖由对应 *_api 目标显式声明，不再默认向全部 runtime 暴露驱动目录。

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
