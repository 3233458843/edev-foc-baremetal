# 保护接入与交互演示

## 在电脑上试一次过温停机

按[使用手册](usage.md)构建并打开 `edev_foc_demo`。启动时加 `--stepper` 可切换至两相步进。主机模拟器独占一个 ANSI 终端，下面的快捷键只在此程序中生效。关断、清故障、降额和参数编辑走真实驱动 API。

| 操作 | 观察 |
|---|---|
| 输入 `start`、`current 0 2` | 电机进入 RUNNING，q 轴给定为 2 A |
| 按 Ctrl-T | 板温升到 75 °C，在 60 °C 预警与 90 °C 跳闸的中点，给定降至 1 A |
| 按 Ctrl-G | 板温回到 25 °C，上限恢复到 2 A。给定保持 1 A，显式输入新给定才可升高 |
| 按 Ctrl-Y，然后输入 `fault first`、`fault temp`、`clearfault` | 95 °C 触发关断，查看首发原因及当时温度。热故障保持期间清除会被拒绝 |
| 按 Ctrl-G，冷却后输入 `clearfault`，再输入 `start` | 先回 READY，新的有效采样和显式启动后回 RUNNING，给定从零开始 |
| 在 READY 输入 `param set trip_a 3`，再输入 `param apply` | 在模拟板批准的范围内降低逐相过流阈值，重启程序后恢复 4 A |

Ctrl-D 退出。`edev_foc_demo --protection-replay` 自动按同一套 API 重放以上温度、关断与恢复过程，用退出码报告检查结果。模拟数值只用于重放；绕组真实温升需要温度测量或已标定的热模型。

## 一块板怎样接入

1. 配置关断路径和两个输出回调。三相使用 `gate + pwm`，两相步进使用 `gate + winding`。门极极性、互补死区、刹车锁存及多个通道同步更新均由功率板落实。开桥前确认反馈新鲜、中性输出已经实际锁存、硬件故障已释放。关桥成功代表物理输出已被禁止。用此[可编译的最小 PORT 示例](../examples/port/minimal.c)分别构建两个目标即可检查调用顺序。
2. 在同一 PWM 周期采集有效相电流、母线电压和电角度，送给 `edev_foc_step()`。两相使用 A、B 两个绕组的有符号电流，步进静止保持也会发热。快速通道阈值按瞬时相电流 A 配置。热模型的长期电流阈值按每个绕组的等效 RMS 电流配置。
3. 直接把硬件比较器／驱动芯片故障接到能够封锁功率级的输入。用另一个定时器或等效独立硬件监视有效控制拍完成，超出板级时限先切断输出再记录原因。复位、关断及恢复过程中维持板级禁止。使能时启动第一次超时计数，此后只在有效运行拍成功提交输出后喂运行看门狗。输出写入刚好遇到刹车时，硬件封锁必须有更高优先级。
4. 软件侧锁存外部原因，在与这一轴串行化的上下文调用 `edev_foc_report_fault()`。每次传入当前所有外部原因的合集。只有物理原因解除后才撤掉相应位。同时有多个外部原因时要保留其余位。独立刹车可先行工作，故障 ISR 无须抢写正在执行的控制实例。
5. 若启用了板温、绕组温度或过载，在固定节拍调用 `edev_foc_supervise()`。向同一实例调用监测、清故障、调参和控制步时遵守既有串行化要求。保持 ADC 和慢速温度监测在 FAULT 中继续工作，给恢复逻辑提供关断后的新鲜反馈。CLEANUP 表示关断尚未确认，应保留硬件上下文并重试 stop。

温度输入用同一个单调毫秒计数器标记**真实采集时刻**。周期调度到达而传感器没有新数据时传 `NULL`，缓存读数沿用原始时间戳。NTC 断线、短路或转换失败时将该通道标记为无效。以下为已启用板温监测的调用示例，`acquired_ms` 与 `now_ms` 共用时间基准。

```c
edev_status_t axis_board_temp(edev_foc_t *motor, uint32_t now_ms,
                              uint32_t acquired_ms, float celsius, bool ntc_ok)
{
    const edev_foc_temperatures_t reading = {
        .board_valid = ntc_ok, .board_c = celsius, .board_time_ms = acquired_ms
    };
    return edev_foc_supervise(motor, now_ms, &reading);
}
```

## 如何选参数

将每块功率板的默认宏放入它自己的配置头，在构造轴配置的 C 文件包含 FOC 头文件前引入。启动前复制配置给每个轴。使用两个温度通道时，每次提交一个完整快照，分别保留各自采集时刻。`max_age_ms` 限制启用温度通道的读数年龄，`max_gap_ms` 限制慢速监测间隔，`cooldown_ms` 定义恢复等待。独立 ADC 看门狗必须按实际硬件计数器配置，其关断时限取决于功率板。

可用 `param keys gains`、`param keys bus`、`param keys board`、`param keys wind` 和 `param keys load` 分组查看可编辑参数。例如 `bus_hyst` 是恢复回差（V），欠压恢复需要达到 `bus_min + bus_hyst`，过压恢复需要降到 `bus_max - bus_hyst`。查看故障可用 `fault help`，其中 `fault first`、`fault active`、`fault seen` 分别对应首发、当前和本次事件累计原因。首次采样与后续现场信息分开保留。

例如在板级头文件定义 `EDEV_FOC_DEFAULT_TRIP_CURRENT_A`、`EDEV_FOC_DEFAULT_BUS_MIN_V`、`EDEV_FOC_DEFAULT_BUS_MAX_V`、`EDEV_FOC_DEFAULT_BUS_HYSTERESIS_V`、`EDEV_FOC_DEFAULT_BOARD_WARN_C`，再用 `edev_foc_config_t cfg = EDEV_FOC_CONFIG_DEFAULT;` 创建配置。补齐实际控制周期、给定上限、PI 和功率板参数，显式设置 `cfg.protection.board_enabled`、`winding_enabled` 或 `overload_enabled`。默认关闭可选通道，已启用的过载模型需要有效的恢复、预警和跳闸电流。[控制配置声明](../include/edev_foc.h) · [保护宏与类型](../include/edev_foc_protection.h)

`cfg.max_current_limit`（A）是板级给定电流硬上限；设置为正值后，Shell 和 C 接口都无法把工作限值调过它。零值兼容旧配置，工作限值须严格小于相电流跳闸阈值。每次启动使用编译配置，运行中 RAM 草稿不写 Flash。

温度阈值按恢复、预警、跳闸顺序排列。启用过载模型时，恢复电流也必须大于零。过载模型按各绕组电流平方累计热负荷，`thermal_tau_ms` 来自电机热时间常数。启用前标定电流偏置、单位和温度传感器。某轴的热模型与使能状态分开，正常停机、启动和改参应保留余热。高速电机在 PWM 禁止后仍可能向母线回馈，电源吸收能力、制动电阻及硬件过压限制由功率板设计保证。

## 目标板实测记录

| 测试 | 实际要记录的量 | 通过条件 |
|---|---|---|
| ADC 中断停止 | 最后一次成功 PWM 提交、超时信号和栅极禁用的边沿 | 独立通道在板级时限内使栅极关闭 |
| PWM 输出中触发硬件故障 | 示波器同时采故障输入、PWM 和实际栅源电压 | 故障保持期间即使更新比较寄存器，桥臂仍被禁止 |
| 控制时限 | MCU、主频、编译器与优化参数，ADC 完成到 PWM 锁存窗口、最大观测延迟、抖动及剩余余量 | 正常、降额、Shell 连续输入和满负载刷新下均赶上本次锁存 |
| 恢复与故障诊断 | 注入欠压、过流或探头异常，查询首次、当前和累计原因 | 故障存在时清除失败。条件恢复后先回 READY，新鲜反馈和显式 start 才能重新出波 |

串口格式化与发送在采样 ISR 之外执行。有界 TX 队列装不下一整次写入时，由板级发送回调报告忙，前台下次刷新重绘。已执行的命令保留结果，应用不得自动重发整条命令。[控制台使用说明](usage.md)
