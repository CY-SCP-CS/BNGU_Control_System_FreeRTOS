# 当前分层验证

| 变更范围 | 最小检查 |
|---|---|
| 私有头、任务编号、模块依赖 | python -B tests/architecture/test_dependencies.py 和 python tools/check_dependencies.py |
| 车型与板型独立编号、必填项、日志和 UI 默认值与非法值 | python -B tests/architecture/test_project_cfg.py |
| Keil 共享文件树、Target 和路径 | python -B tests/architecture/test_keil.py |
| 启动对象创建与回滚 | python tests/startup/run_tests.py |
| 调度、启动阶段、跨 tick 健康统计 | python tests/runtime/run_tests.py |
| 底盘转向及移植回归 | python tests/port/run_tests.py |
| 公共接口、构建和发版 | python tools/check_project.py |

共享 Keil 工程使用 Arm Compiler 6 和 portable/GCC/ARM_CM4F。完整检查对照两块板的 TEXT 清单和 Keil 实际启用源文件。XML 检查不能代替 µVision 实编。

PORT_READY 后运行的通信服务每批检查初始化失败状态，失败后在下一批入口进入等待。已开始的一批允许结束。诊断任务可继续运行。启动阶段的对象回滚仅针对调度器启动前的创建失败。

周期任务配对调用 period_wait 和 profile_end。max_completion_us 从计划释放到本轮结束，含唤醒延迟和抢占。deadline_misses 统计完成达到或超过下一周期边界的轮数，missed 统计跳过的节拍，两者分别解读。健康快照的 tick 是报表起始时间，判断数据新鲜度时使用各项复制后的实际时间。

台架记录应包括提交号、预设、持续时间、输入负载、漏周期与超期增量、最大完成时间、栈最低余量和各队列丢包增量。转向另记录低速连续跨界、90° 附近切换和零速保持的波形。主机通过不能替代带负载验证。

# 项目检查入口

在工程根目录执行：

```powershell
python tools/check_project.py
```

默认在 Git 仓库执行工作区及暂存区的 git diff --check、完整主机测试、6 个正式预设及启用教学对象的 EXAMPLES_TEXT 构建、按编译数据库审查依赖和板型源码隔离。默认构建目录为 build/checks，可用 --build-root 指定。
只运行主机检查可用 `python tools/check_project.py --host-only`，可用 --cc 指定本机 GCC。
Self_core 的 C 编译启用 -Wall -Wextra -Werror，第三方代码不继承该策略。正常固件构建默认执行依赖检查；APP_CHECK_DEPENDENCIES=OFF 仅用于明确选择跳过该步骤，完整检查命令仍独立审查。

CAN1／CAN2 分层回归还包含不链接车型实现的公共编解码测试，两个板型均验证云台与底盘报文、字节倍率及元数据；车型层只实现设备映射。依赖测试阻止核心协议重新引入车型常量，以及哨兵设备映射重新承载公共协议。

底盘与云台命令的协议回归统一调用 app_core_can_decode()；不依赖私有分类解码函数。CAN 任务过期处理保持私有，已有过期边界断言归入 tests/can，测试通过同一翻译单元包含真实任务实现，不增加生产接口。

本轮增加了 CAN 零等待／竞争失败测试、按板型创建对象的失败注入，以及无符号换算非法输入测试。启动创建失败注入点由云台 17／底盘 15 降至 16／12，包含线程创建步骤。
临时旧／新控制输出对照覆盖两个板型各 119 次现有回归中的控制调用，所比较字段差值为 0；不能外推为任意输入下的形式化等价或实车时序验收。

## 历史验收记录

以下保留原记录；当前构建和接口以以上入口及工程代码为准。

# 架构验收记录

2026-11-13 本轮验证范围与策略变化见 [整改说明](ARCHITECTURE_REFACTOR_20261113.md)。
新增架构反例、启动回滚、输入时效与恢复测试；统一入口为 `tests/host/run_tests.ps1`。

## 已执行

- 云台/底盘 × TEXT/VOFA 四种暂存固件配置编译、链接通过。
- 主机 SI 边界回归通过：65536 组 CAN 速度指令输入输出逐字节一致；全部编码器和 int16 RPM 原始值恢复一致；独立裁判解析实例状态隔离。

## 尚待完成的验收

- 当前 IMU 算法和启动装配已有主机回归；UART/SPI DMA 与目标 RTOS 调度的完整故障注入仍待补齐。
- 完整控制输入序列下的旧/新算法等价，尤其欧拉角 degree/rad 浮点往返带来的误差及最终整数输出。
- 多实例 UART/SPI DMA 忙、中止、恢复及注册回滚的完整故障注入。
- 全部历史函数注释补齐及人工语义核对；`tools/check_architecture.py --strict-docs` 输出缺项，不能把普通模式扫描完成等同于文档验收通过。
- Doxygen 诊断需要安装 doxygen 后在工程根目录执行 `doxygen docs/Doxyfile`。
- 静态内部头越界、层级及循环检查已新增；具体团队职责仍由团队分工明确。
- 上板 60 秒控制计数/时延/栈堆水位、全部模式、急停和断线行为对照。

因此本记录仅证明所列构建和边界测试，不声明整体优化方案已全部验收或可直接驱动机构。
