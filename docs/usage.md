# 裸机 FOC 使用手册

第一次尝试可以从 PC 上的模拟控制台开始，再把同一套调用接到开发板。库实现单轴 dq 电流闭环。板级提供转子电角度、绕组电流和同步输出。速度环、位置环若由应用实现，其输出可作为电流给定。使用 STEP/DIR 脉冲接口的步进驱动器不能直接接收本库的双绕组电压指令。[按平台接入](platforms.md)

单绕组、单霍尔的 H 桥驱动使用[单相霍尔模式](single-hall.md)，Shell 使用 `current <A>`，三相和步进使用 `current <id> <iq>`。

## 1. 在电脑上走一遍

准备 C99 编译器、CMake、Ninja 和两个源码包。从含 FOC `CMakeLists.txt` 的目录执行。把引号中的路径替换为含 `src/edev_shell.c` 的 **Shell 包根目录**。Windows 可在 MinGW-w64 GCC 的终端执行，Linux/macOS 可使用系统的 GCC/Clang。

```sh
cmake -S . -B build-guide -G Ninja -DEDEV_FOC_WITH_SHELL=ON "-DEDEV_SHELL_DIR=/path/to/edev-shell" -DBUILD_TESTING=ON
cmake --build build-guide
ctest --test-dir build-guide --output-on-failure
```

Windows PowerShell 运行 `.\build-guide\edev_foc_demo.exe`，Linux/macOS 运行 `./build-guide/edev_foc_demo`。追加 `--stepper` 切换到两相，`--replay` 输出一段可重复的 ANSI 会话并退出。交互模式按 Ctrl-D 退出。终端至少 80 列 × 16 行。只用核心时将 `EDEV_FOC_WITH_SHELL` 设为 `OFF`，可以省去 Shell 路径，可运行核心保护测试与三种 PORT 示例。

在**主机演示**中逐行输入下列命令。演示给出固定 24 V 和零电流反馈，适合看状态和输出如何变化。下面的增益、电流值仅供这次模拟使用。

```text
param get kp_q
param set kp_q 1.25
param get kp_q
param apply
start
current 0 0.2
stop
```

第二次查询会显示 active 和 pending，提交后 `[edits]` 消失。`start` 成功后第一行变为 RUNNING，`current` 将 q 轴目标改为 200 mA。三相面板显示 A/B/C 占空比的千分值，两相面板显示 A/B 带符号的绕组电压比千分值。模拟反馈始终为零，因此它不能验证真实电流跟踪效果。[完整主机程序](../examples/host/main.c)

按 Ctrl-T、Ctrl-Y、Ctrl-G 可模拟升温、过温和冷却。加上 `--protection-replay` 可自动演示并检查恢复过程。[逐步操作与预期读数](protection.md)

## 2. 向固件加入源文件

以下路径分别相对于 FOC 包和 Shell 包。只选择一行配置，每个源文件参与编译一次。

| 使用方式 | 源文件 | 编译器头文件目录 |
|---|---|---|
| 只有电流环 | FOC 的 `src/edev_foc.c`、`src/edev_foc_topology.c`、`src/edev_foc_protection.c` | FOC 的 `include` |
| 电流环 + 控制台 | 上一行全部，另加 FOC 的 `components/shell_binding/edev_foc_console.c`、`components/shell_binding/edev_foc_shell_binding.c`，Shell 的 `src/edev_shell.c` | 上一行目录、FOC 的 `components/shell_binding`、Shell 的 `include` |

保留 `src/edev_foc_internal.h` 与核心实现同目录。固件使用 C99 或更新的 C 编译模式，链接数学库（GNU 工具链需要时将 `-lm` 放在对象文件之后）。保留 NaN/Inf 检查，避免对核心启用假定所有值有限的 `-ffast-math`。包含 Shell 时还要有整数 `snprintf` 和标准字符串函数。两个包随附的 `edev_status.h` 定义相同。电机、控制台和端口上下文放在能覆盖整个使用期的存储中。多个电机可以共用同一张静态回调表，每个电机各有实例、配置和硬件上下文。

## 3. 板级需要提供什么

| 项目 | 三相 BLDC/PMSM | 两相双极步进 |
|---|---|---|
| `cfg.topology` | `EDEV_FOC_3PH` | `EDEV_FOC_STEPPER_2PH` |
| 反馈 | ia、ib、ic，单位 A。两电阻采样须由板级在有效窗口重构第三相 | ia、ib 为 A/B 两个绕组的有符号电流，ic 被忽略 |
| 输出回调 | `pwm(ctx,a,b,c)` 同步提交三路归一化占空比；零电压时为 0.5/0.5/0.5 | `winding(ctx,a,b)` 同步提交两个有符号绕组电压比；零电压时为 0/0 |
| 公共回调 | 两者均实现 `gate(ctx,on)`。关闭成功代表功率级已被禁止；开启时确认中性输出已生效、采样新鲜且硬件故障已释放 | 同左 |

控制周期由板级 PWM/ADC 确定。一次调用提交一个同周期的 `edev_foc_sample_t`，含标定后的相电流、`bus_voltage`（V）、`electrical_angle`（电弧度，折返到 ±2π 以内）和 `hardware_fault`。编码器先经方向、零偏和电周期换算。三相常用机械角乘极对数，两相步进使用该电机的每机械圈电周期数。先在功率级关断时检查偏置和角度方向。异步读取编码器时，板级需要把角度对齐到采样时刻。

下面是一份 **板级应用 C 文件** 的最小三相接法。三个 `axis_*` 是本例定义的应用函数，两个 `board_*` 需要由板级实现。这里的数值仅为展示接口；第一次初始化刻意保留零增益，用于检查反馈。

```c
#define EDEV_FOC_DEFAULT_CURRENT_LIMIT_A 1.0f
#include "edev_foc.h"

extern edev_status_t board_gate(void *ctx, bool on);
extern edev_status_t board_pwm(void *ctx, float a, float b, float c);

static edev_foc_t motor = EDEV_FOC_INITIALIZER;
static const edev_foc_ops_t hw = { .gate = board_gate, .pwm = board_pwm };

edev_status_t axis_init(void *board)
{
    const edev_foc_config_t cfg = {
        .topology = EDEV_FOC_3PH, .dt = 0.0001f, .params = EDEV_FOC_PARAMS_DEFAULT,
        .trip_current = 2.0f, .bus_min = 8.0f, .bus_max = 30.0f, .duty_margin = 0.05f
    };
    return edev_foc_init(&motor, &cfg, &hw, board);
}

/* ADC 完成后调用。sample 由板级在当前周期填好。 */
edev_status_t axis_sample(const edev_foc_sample_t *sample)
{
    return edev_foc_step(&motor, sample);
}

/* 前台持有该轴临界区，且 READY 已收到一帧有效反馈。 */
edev_status_t axis_start(void)
{
    return edev_foc_start(&motor);
}
```

步进接法将配置切到 `EDEV_FOC_STEPPER_2PH`，回调表改为 `{ .gate = board_gate, .winding = board_winding }`。其签名为 `edev_status_t board_winding(void *ctx, float a, float b)`。例如 a = −0.20 表示 A 绕组目标平均电压为负的 0.20 倍母线电压，如何写双 H 桥由板级选用的衰减/调制模式决定。[拓扑映射源码](../src/edev_foc_topology.c)

做板级单元测试时可用两组可手算的输入核对换算方向。电角度 0 时，三相电流 (1, −0.5, −0.5) A 应得到 id ≈ 1 A、iq ≈ 0 A。两相步进 ia = 1 A、ib = 0 A，将角度改为 π/2 时，应看到 id ≈ 0 A、iq ≈ −1 A。在模拟输入或 READY 关断状态先对上这两个读数，再查编码器方向、相序与零位。

## 4. 看懂一个控制周期与启停

```mermaid
flowchart LR
    S[同步电流 / 母线 / 电角度] --> C[校验采样]
    C --> T[三相 Clarke 或两相直取 αβ]
    T --> P[Park 变换得到 id iq]
    P --> R[RUNNING 时做 dq PI 和电压限幅]
    R --> V[逆 Park]
    V --> H[三路 PWM 或双绕组输出]
    P --> D[状态快照]
    H --> D
    D --> UI[前台面板]
```

1. 上电保持功率级禁止，完成 PWM、ADC、角度传感器和硬件保护配置。初始化成功后是 **READY**。此时 `step` 更新采样和 id/iq，保留关断状态。
2. 收到有效样本后，前台在该轴临界区调用 `start`。库先分组写中性输出，再调用 `gate(true)`。若本周期只写入了 PWM 影子寄存器，端口必须确认实际生效才能开桥。避免在屏蔽控制中断时等待依赖该中断的事件。
3. 启动会把给定和积分器清零。启动成功后调用 `edev_foc_set_current(&motor, id_A, iq_A)` 或输入 `current <id_A> <iq_A>`。每次采样按实测电角度求出 id/iq，根据误差计算电压矢量并限幅，最后提交当前拓扑的所有通道。[控制与状态机](../src/edev_foc.c)
4. 正常 `stop` 确认关断并回 READY，同时使旧反馈失效。下一次启动前先让 ADC 送入新样本。结束时停止调度访问，先卸载控制台，再调用 `edev_foc_deinit`。只有 deinit 成功才能释放硬件上下文。直接从应用调用 API 也要和该轴采样中断串行化。

## 5. 配置、调参和控制台

| 设置 | 单位 / 含义 | 检查 |
|---|---|---|
| `dt` | 两个控制样本间的秒数 | 0 < dt ≤ 0.01；按实际 ADC 帧率填写 |
| `kp_d / kp_q`、`ki_d / ki_q` | V/A、V/(A·s) | 分别为 0…100000、0…1000000，仅代表软件可接受范围 |
| `current_limit`、`trip_current` | 给定矢量幅值上限、各相实测电流绝对值跳闸阈值，均为 A | 0 < limit < trip ≤ 100000；达到 trip 即触发 |
| `bus_min / bus_max` | 允许母线电压范围，V | 0 < min < max ≤ 100000 |
| `duty_margin` | 三相占空比两端预留；两相幅值上限为 1 − 2 × margin | 0 ≤ margin < 0.5 |

在构造配置的应用 C 文件包含头文件之前定义宏，或把这些宏加到该文件的编译选项中。`EDEV_FOC_PARAMS_DEFAULT` 展开时使用 `EDEV_FOC_DEFAULT_KP_D`、`EDEV_FOC_DEFAULT_KI_D`、`EDEV_FOC_DEFAULT_KP_Q`、`EDEV_FOC_DEFAULT_KI_Q` 和 `EDEV_FOC_DEFAULT_CURRENT_LIMIT_A`。五项出厂值均为零，初始化至少需要给出正的电流限值。也可以直接在每个轴的 `.params` 指定参数。[公开 API 与字段](../include/edev_foc.h)

启用控制台后，把下面片段接在上例同一 C 文件中。应用启动先检查 `axis_init` 的返回值，再调用 `axis_console_attach`。输出回调只在前台执行，enter/leave 覆盖前台访问电机的时间，包括启停回调。单核裸机保存并恢复先前的 IRQ 屏蔽状态。板级直接调用电机 API 时须遵守同一保护范围。

```c
#include "edev_foc_console.h"

static edev_foc_console_t console = EDEV_FOC_CONSOLE_INITIALIZER;

edev_status_t axis_console_attach(const edev_foc_console_port_t *port)
{
    return edev_foc_console_init(&console, &motor, port);
}
```

`port` 填 `.ctx, .write, .enter, .leave` 即可注册全部 FOC 命令。前台取到字节后调用 `edev_foc_console_feed(&console, byte)`，按选定周期调用 `edev_foc_console_refresh(&console)`，例如每 200 ms。RX 溢出时，板级清掉受损积压，前台在已初始化的控制台上调用底层的 `edev_shell_input_lost(&console.shell)`，隔离到下一次回车。传输失败可在恢复后刷新页面，已执行的命令不要重发。[控制台 API](../components/shell_binding/edev_foc_console.h)

| 命令 | 效果 |
|---|---|
| `param`、`param get kp_q` | 列出键，读取生效值；有草稿时同时显示 pending |
| `param set kp_q 1.25` | 暂存一个数值。基础键为 `kp_d ki_d kp_q ki_q limit_a`，保护键见[保护指南](protection.md) |
| `param apply`、`param discard` | READY 才能整组提交。discard 清除草稿 |
| `start`、`current 0 0.2`、`stop` | 启动、设置 d/q 给定（A）、关断 |
| `clearfault` | 原因已解除、收到健康的故障后样本、满足启用通道的恢复条件后，从 FAULT 回 READY |
| `status`、`watch off`、`watch on`、`clear` | 显示面板、暂停/恢复面板数据读取、重绘固定页面 |

用 C 调参时先 `edev_foc_get_params` 读全组，在副本上改值，再于 READY 调用 `edev_foc_apply_params`。FOC Console 首次编辑会记录整组原值，提交时用 `edev_foc_apply_tuning_if` 比较；若应用已更新了有效参数，Shell 返回 CONFLICT，先 discard、重读再编辑。提交立即更新 RAM，同时清零给定和积分器，重启将重新读取编译配置。

## 6. 首次联调时怎样判断问题

| 现象 | 下一步 |
|---|---|
| init 返回 INVALID_ARG / UNSUPPORTED | 对照参数范围，检查所选拓扑是否有对应输出回调。初始化时关断失败则检查 CLEANUP。 |
| start 返回 INVALID_STATE | 在临界区读取 `edev_foc_get_status`，检查 READY、`sample_valid`、`sample_sequence` 是否递增。stop 后需要新样本。 |
| RUNNING 但输出总是中性 | 看 `ref_q/ref_d` 是否在 start 后设置，再看实际增益、电流反馈以及给定与反馈之差。 |
| 运行中进入 FAULT | 查看 `last_error`、母线、各相电流和驱动器故障脚。排除原因后 clearfault，再取新样本。 |
| 显示 CLEANUP / Gate-off unconfirmed | 立即核对独立关断通道和 `cleanup_error`。保留上下文，重试 stop 确认关断进 FAULT，或重试 deinit 到 OFF。 |
| 采样停止，但面板仍有最后一组数 | `sample_valid` 表示上次接收结果。由独立板级超时/硬件保护检测丢采样并禁止功率级。 |

速度验收在目标板进行。用 GPIO 或周期计数器测 ADC 完成至整组 PWM 提交的最坏延迟，再测打开面板、持续输入、限幅和关断时的延迟。以实际 PWM 锁存边沿为截止点。PC 回放检验交互和软件状态。[回归与板上验收记录](../VERIFICATION.md)
