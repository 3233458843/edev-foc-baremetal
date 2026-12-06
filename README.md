# edev-foc-baremetal

可移植的 C99 裸机 FOC 核心，支持三相 BLDC/PMSM、两相双极步进和单相数字霍尔无刷电机。核心不依赖 Zephyr、RTOS 或堆分配；应用持有实例，板级只提供门控、PWM/绕组输出和 ADC 快照。

第一次使用可跟随[中文使用手册](docs/usage.md)在电脑上完成一次启动、给定电流、停机和改参。接开发板时按[平台接入指南](docs/platforms.md)准备工程、采样中断、输出回调和串口控制台。

要接入硬件刹车、采样超时、温度和绕组过载，请参见[保护接入与交互演示](docs/protection.md)。

单绕组无刷电机和 N+P H 桥使用[单相数字霍尔换相](docs/single-hall.md)，可在主机上用 `--single-hall` 启动交互演示。


PY32F002BF15P 实板示例包含 GPIO、TIM1、ADC、串口和 main.c。[接线和启动指南](examples/py32f002b/README.md)

## 最短接入路径

1. 编译 `src/edev_foc.c`、`src/edev_foc_topology.c`、`src/edev_foc_protection.c`，包含 `include/`。
2. 静态声明 `edev_foc_t motor = EDEV_FOC_INITIALIZER`，填写 `edev_foc_config_t`，调用 `edev_foc_init()`。
3. 在 ADC/PWM 同步的控制中断中构造 `edev_foc_sample_t` 并调用 `edev_foc_step()`；主循环调用 `start/stop/set_current`。
4. 用独立板级看门狗监视有效控制拍。超时时由板级直接封锁输出，再将故障锁存状态提交给库。

```c
/* 示例板按 1 A 给定限幅。移植时按实际电机与功率级选值。 */
#define EDEV_FOC_DEFAULT_CURRENT_LIMIT_A 1.0f
#include "edev_foc.h"

static edev_foc_t motor = EDEV_FOC_INITIALIZER;
static const edev_foc_ops_t ops = {
    .gate = board_foc_gate, .pwm = board_foc_pwm,
};
static const edev_foc_config_t cfg = {
    .dt = 0.0001f, .topology = EDEV_FOC_3PH,
    .params = EDEV_FOC_PARAMS_DEFAULT, .trip_current = 8.0f,
    .bus_min = 12.0f, .bus_max = 32.0f, .duty_margin = 0.05f,
};
static edev_status_t motor_setup(void *board_ctx)
{
    return edev_foc_init(&motor, &cfg, &ops, board_ctx);
}
/* ADC ISR: edev_foc_step(&motor, &sample); */
```

库中四个 PI 增益的初值都是零。上面的例子可以初始化并检查采样，闭环驱动前需要通过宏、配置或 Shell 设置适合电机的增益。软件给定电流上限必须大于零，且小于逐相保护阈值 `trip_current`。

步进电机把拓扑改为 `EDEV_FOC_STEPPER_2PH`，并提供 `.winding(ctx, a, b)`；`a/b` 是带符号的归一化绕组电压。三相拓扑的 `.pwm()` 接收 0 到 1 的三路占空比。

## 宏默认值与运行时参数

`EDEV_FOC_DEFAULT_KP_D`、`EDEV_FOC_DEFAULT_KP_Q`、`EDEV_FOC_DEFAULT_KI_D`、`EDEV_FOC_DEFAULT_KI_Q` 和 `EDEV_FOC_DEFAULT_CURRENT_LIMIT_A` 可在包含头文件前用编译宏覆盖。运行时通过 `edev_foc_get_params()` / `edev_foc_apply_params()` 修改整组参数；只有 READY 状态允许提交，提交后下次 `start` 生效，参数不自动保存到 Flash。

## Letter Shell 风格控制台

启用 `EDEV_FOC_WITH_SHELL`，把 `components/shell_binding/` 和 edev-shell 的 `include/`、`src/edev_shell.c` 加入工程。应用只需一次初始化：

```c
static edev_foc_console_t console = EDEV_FOC_CONSOLE_INITIALIZER;
static edev_status_t console_setup(void *board_ctx)
{
    const edev_foc_console_port_t port = {
        .ctx = board_ctx, .write = uart_write,
        .enter = irq_save, .leave = irq_restore,
    };
    return edev_foc_console_init(&console, &motor, &port);
}
```

前台把 UART 收到的每个字节交给 `edev_foc_console_feed()`，按约 200 ms 调用 `edev_foc_console_refresh()`。控制中断调用 `edev_foc_step()`。`enter/leave` 用于前台读取快照和参数、提交参数、设置给定电流以及启停和清故障。启停等操作可能在临界区内调用板级 gate 或 PWM 回调，因此回调必须有界且不能等待中断。面板格式化和串口输出均在恢复中断后执行。内置命令为 `start`、`stop`、`clearfault`、`current <id_A> <iq_A>`、`fault` 和 `param get/set/apply/discard`。

## 构建与测试

```text
cmake -S . -B build-host -G Ninja -DEDEV_FOC_WITH_SHELL=ON "-DEDEV_SHELL_DIR=/path/to/edev-shell" -DBUILD_TESTING=ON
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

控制台是 ANSI 80×16 固定面板，Shell 参数只保存在 RAM。真实电机的采样极性、电角度、PWM 更新时序、硬件过流和 gate 关断仍需在目标板上验证。
