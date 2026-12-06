# FOC 平台接入指南

先让 [主机示例](usage.md) 显示 READY，再选下表中和板子对应的一节。板级最终交付三个东西：一帧同步的 `edev_foc_sample_t`、一个可确认关断的 `gate`，以及一种成组更新的输出。需要串口调参时再加入控制台。引脚、刹车极性、电流标定、编码器零位、死区和保护阈值均来自实际原理图、驱动器和电机。

| 开发环境 | 集成位置 | 首先确认 |
|---|---|---|
| STM32CubeIDE / CubeMX / Keil / IAR | 用户源文件组 + BSP | TIM 触发 ADC 与比较值装载边沿 |
| GD32 ARM / RISC-V | 厂商示例或现有 CMake target | TIMER、插入组 ADC、中断屏蔽方式 |
| ESP32 / ESP-IDF | ESP-IDF 组件 | 所选 SoC 的 MCPWM、ADC 同步方案、浮点执行上下文 |
| RP2040 / RP2350 | Pico SDK 的应用 target | PWM slice 对齐、独立关断和 ADC 实际采样时刻 |
| NXP i.MX RT | MCUXpresso SDK 的板级工程 | FlexPWM、交叉触发、ADC 完成时刻 |
| TI C2000 | CCS / C2000Ware，电流环与串口分别评估 | ePWM 同步、ADC SOC、C28x 的 16 位字节 |
| FreeRTOS / RT-Thread | 上述 MCU 的 BSP + 前台任务 | 谁访问同一电机、哪个 IRQ 会抢占 |
| Windows / Linux / macOS | 自带主机演示 | ANSI 交互、参数编辑、两种拓扑的面板 |

各平台共用同一组[保护信号、监测时限与台架验收步骤](protection.md)。

PY32F002B 的 N+P 全桥、霍尔信号、同步采样和两个 PORT 回调见[单相换相接入指南](single-hall.md)。

## 工程接线

非 CMake 工程按 [源文件清单](usage.md) 添加三个或六个 C 文件，包含目录加入工程设置，同时保留相对目录结构。不要把测试、主机 `main.c` 加入固件。CMake 固件也可直接写入已有 target。下例假设项目已创建 `firmware`，两个源码包分别放在项目根的 `vendor/foc` 和 `vendor/shell`。

```cmake
set(FOC "${CMAKE_CURRENT_SOURCE_DIR}/vendor/foc")
set(SHELL_SRC "${CMAKE_CURRENT_SOURCE_DIR}/vendor/shell")
target_sources(firmware PRIVATE
    "${FOC}/src/edev_foc.c" "${FOC}/src/edev_foc_topology.c" "${FOC}/src/edev_foc_protection.c"
    "${FOC}/components/shell_binding/edev_foc_console.c"
    "${FOC}/components/shell_binding/edev_foc_shell_binding.c"
    "${SHELL_SRC}/src/edev_shell.c")
target_include_directories(firmware PRIVATE
    "${FOC}/include" "${FOC}/components/shell_binding" "${SHELL_SRC}/include")
target_compile_features(firmware PRIVATE c_std_99)
# GNU 工具链单独提供数学库时
target_link_libraries(firmware PRIVATE m)
```

## STM32 · CubeMX、HAL 或 LL

1. 在 CubeMX 为芯片分配高级定时器（支持时选 TIM1/TIM8）、同步 ADC 通道、角度反馈和独立调试串口。配置互补输出时按功率级设死区、关闭状态和 break 输入。先使定时器/采样可运行，并保持门极禁止。将板级适配放在 `Core/Src/board_foc.c` 等用户文件，生成器管理的回调入口放在 USER CODE 区。
2. 查该器件的 TIM→ADC 触发矩阵，在有效电流窗口触发 ADC。支持注入组时可在转换完成回调中读取各 rank；采用规则组 + DMA 时在一帧完整后处理。中心对齐定时器可能每周期出现两个事件，用示波器确认实际 step 频率，将其倒数写入 `dt`。
3. 三相 `pwm` 将 a/b/c 转成各通道比较值，使用 CCR 预装载并保证在同一更新事件生效。步进 `winding` 将两路有符号指令映射到双 H 桥，跨定时器时还要同步更新。启动阶段验证中性比较值已装载，故障关断优先使用硬件 break 和栅极驱动禁能。曾写入“关闭”寄存器只是一项动作，板级应按硬件能力确认关断结果。
4. 单核、裸机且前台与一个普通控制 IRQ 共享电机时，可用下列 CMSIS 回调对。保留原 PRIMASK，开关仅包围一次有界的电机调用。若系统约束不能全局屏蔽普通 IRQ，应改为保存/屏蔽/恢复访问该轴的 IRQ，保留硬件刹车通路。串口 RX 进队列，TX 在恢复中断后执行。

```c
#include <stdint.h>
#include "stm32f4xx.h"   /* 换成所用产品系列的 CMSIS 设备头 */

uintptr_t board_enter(void *ctx)
{
    (void)ctx;
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return (uintptr_t)previous;
}

void board_leave(void *ctx, uintptr_t previous)
{
    (void)ctx;
    __set_PRIMASK((uint32_t)previous);
}
```

在 CubeIDE 添加源码目录、包含目录后 Build Project。在 Keil MDK 将 C 文件添加到用户组，设置 C99 和 C/C++ Include Paths。在 IAR EWARM 的 C/C++ Compiler → Preprocessor 添加相同目录，文件以 C 编译。FPU 与浮点 ABI 要与启动文件、BSP 和数学库一致。先观察 READY 时采样计数连续增长，再用示波器验证零电压比较值装载、break 禁能和整组输出边沿。[STM32Cube MCU 软件包](https://www.st.com/en/embedded-software/stm32cube-mcu-mpu-packages.html)

## GD32 · 标准外设库，ARM 或 RISC-V

1. 从**对应料号**的 TIMER PWM 和 ADC 触发示例开始，把上述 C 文件组加到相同应用目标。以 GD32F10x 为例，可用高级 TIMER0 配合支持的 ADC 插入组。按参考手册选择外部触发源，配置通道顺序、采样周期和每帧触发次数。
2. F10x 标准库的 `ADC_INT_FLAG_EOIC` 表示插入组转换完成；在处理程序确认/清除该事件、用 `adc_inserted_data_read` 取得本组样本，填 A、V、rad 后送入 `step`。三相通道不足时，仅在采样拓扑允许的窗口重构第三相。输出端可用 `timer_channel_output_pulse_value_config` 写比较值，配合通道影子装载和同一更新边沿。
3. ARM 型号按所用 Cortex-M 的 CMSIS 规则保存中断状态。GD32VF 等 RISC-V 型号使用该 SDK 的 CSR/ECLIC 临界区机制，恢复进入前的中断使能，不能照抄 PRIMASK。USART RX 中断/DMA 只传字节到前台。实测相位和软件浮点耗时，尤其是无单精度 FPU 的产品。不同 GD32 系列的 ADC/TIMER 编号与触发选项需查对应手册。[GD32 技术文档](https://www.gd32mcu.com/en/download)

## ESP32 · ESP-IDF 组件

以下组件布局适用于已有 ESP-IDF 应用。在 `components/edev_drive/` 下放置 `foc/` 与 `shell/` 两包，另建下列 `CMakeLists.txt`。主应用组件通过 `PRIV_REQUIRES edev_drive` 使用它。板级 MCPWM、ADC、UART 所需的驱动组件声明在调用它们的 BSP 组件中。

```cmake
idf_component_register(
    SRCS "foc/src/edev_foc.c" "foc/src/edev_foc_topology.c" "foc/src/edev_foc_protection.c"
         "foc/components/shell_binding/edev_foc_console.c"
         "foc/components/shell_binding/edev_foc_shell_binding.c"
         "shell/src/edev_shell.c"
    INCLUDE_DIRS "foc/include" "foc/components/shell_binding" "shell/include")
```

1. 在已激活的 IDF 终端、应用根目录执行 `idf.py set-target esp32s3`（示例型号），然后 `idf.py build`。按料号核对 MCPWM、可用比较器、ADC 触发/外部同步 ADC 及故障输入，优先选用可测量且可重复的采样链。连续 ADC DMA 有数据只说明发生过采样，还需确认相对 PWM 的采样时刻。
2. 在支持新版 MCPWM 的芯片上，由板级配置 timer、operator、comparator、generator、dead time、fault/brake。比较器可选择同一装载事件，如 `update_cmp_on_tez`。端口用 `mcpwm_comparator_set_compare_value` 提交比较值，并核对所有写入都赶上该事件。启动还需确认实际激活的比较值。用硬件故障输入做独立关断。
3. 本库在 step 内执行浮点和 libm。按目标、IDF 版本、FPU 上下文和缓存/IRAM 约束检查 ISR 调用链。若 ISR 不支持这条调用链，用采样中断发布**完整帧**并唤醒固定核的控制任务。先量出最迟唤醒及提交时间，只有满足锁存截止点时才采用该方案。板级闸门与超时监视应能独立处理漏帧。
4. 若控制和前台都在同一核的任务里，按实际访问者选互斥保护；若有控制 ISR，则保护方案必须覆盖该 ISR 且有界。跨核只屏蔽本核中断无法保护另一核，可将同一轴的所有访问归到一核，或让所有参与方遵守同一 ISR 兼容的同步协议。绑定回调 `enter/leave` 要与这个方案配套。Shell 单一任务独占 UART，可选独立 UART 避开启动日志。[ESP-IDF MCPWM 指南](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/mcpwm.html)

## RP2040 / RP2350 · Pico SDK

在现有 Pico SDK 工程 `add_executable` 之后加入通用 CMake 片段，替换 target 名称。板级可链接 `pico_stdlib hardware_pwm hardware_adc hardware_irq hardware_sync`，使用 DMA 时再加 `hardware_dma`。根据开发板设置 `PICO_BOARD` 并构建固件。各型号、内核选择和浮点开销需按实际配置测量。

使用硬件 PWM slice 时先做 GPIO→slice/channel 映射，同一 slice 的 A/B 共享计数器。跨 slice 输出要同步启用、对齐计数和锁存时刻。RP2040 若使用外接栅极驱动器，要明确死区、上下管互锁和独立关断由谁提供。自由运行 ADC FIFO/DMA 需要额外设计与 PWM 的相位关联；可以在确认延迟预算后由确定的 PWM 事件安排采样，或选用硬件同步的外置 ADC。双核执行时让同一轴的前台操作和采样处理归属同一核，或实现双方共同遵守的跨核保护。单核裸机适用 `save_and_disable_interrupts()` 与 `restore_interrupts(saved)`。先同时量取 PWM 边沿和采样脉冲，再开启闭环。[Pico SDK 硬件 API](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html)

## NXP i.MX RT · MCUXpresso SDK

从目标 EVK 的 FlexPWM 和 ADC 硬件触发示例创建 BSP。导入 C 文件、包含目录及 SDK 的真实外设驱动。对于带 eFlexPWM、XBARA、ADC_ETC 的型号（如 RT1060），先把 PWM 事件经交叉开关路由到 ADC_ETC，由完成中断读取同一触发链的全部结果。在 `pwm` 回调中写入各子模块缓存的比较值，并用共同的 LDOK / reload 边沿生效。将驱动器 fault 路由到 PWM 的故障通道。启用数据缓存时，要保证 ADC DMA 缓冲的一致性和内存可达性。用 LPUART 承载 Shell，前台用同核 CMSIS 保护或 BSP 等效机制读状态。板上同时检查 fault 的输出覆盖以及多子模块更新时刻。[MCUXpresso SDK 文档](https://mcuxpresso.nxp.com/mcuxsdk/latest/html/)

## TI C2000 · CCS / C2000Ware

从对应器件的 ePWM 触发 ADC SOC 示例开始，在 CCS 工程加入三个核心 C 文件和 FOC 头文件目录，使用支持 C99 的 C28x CPU 编译配置。先编译和链接核心，确认运行库提供单精度数学函数。用 ADC 完成中断读出对应 SOC 的结果并调用 step，ePWM 的 CMPA/B 影子寄存器选择统一装载事件，多模块使用相同的时基。用 Trip Zone 路由独立关断信号，按板级闸门状态实现 gate。同步测量 SOCA 触发与 PWM 实际装载边沿。

C28x 的 C 字节通常为 16 位。控制台公开接口用到了精确 8 位的 `uint8_t` 并假定字节流与 ASCII 长度对应，不能将完整组合包直接声明为兼容。评估时先在 C28x 上构建纯 FOC，再选择由可用的 8 位字节处理器承载 Shell，或单独设计并验证串口字节适配。选用双处理器时，命令转发和一致性快照由应用实现。本次未用 TI 工具链构建。[C2000Ware](https://www.ti.com/tool/C2000WARE)

## 已有 FreeRTOS / RT-Thread 或 Arduino 工程

- **FreeRTOS / RT-Thread**。保留芯片自己的 PWM/ADC 链。让 Shell 只在一个普通任务中消费 RX、处理命令和刷新。ISR 使用该端口允许的 FromISR 通知、队列或 BSP 自有环形缓冲。核实 `taskENTER_CRITICAL` 等机制的中断优先级阈值能覆盖控制 IRQ；普通任务 mutex 无法与 ISR 互斥。RT-Thread 下可用 UART 设备 RX 通知唤醒 Shell 线程，FinSH 与此 Shell 分配不同输出端口。所有 RTOS 依赖停留在 BSP。
- **Arduino / PlatformIO**。把上述 C 源及其头文件作为本地库编译，在应用侧建 `drive_port.c`。让该 C 文件持有实例与 C99 指定初始化器，通过带 `extern "C"` 保护的薄头文件向 sketch 暴露 `setup_drive`、前台轮询之类的自定义入口。`setup()` 初始化，`loop()` 处理串口。控制周期使用芯片 SDK 的定时器/ADC 后端；核对所选 Arduino core 是否提供同步输出、故障关断和采样功能。

## 验收与已验证范围

| 层级 | 验收动作 |
|---|---|
| 主机 | 用手册命令运行 CTest 全集；分别运行两种拓扑的 `--replay`；命令行输入半段时面板刷新，草稿应保留 |
| 编译 | 用目标 CPU、ABI、优化级别编译核心和可选控制台，并在真实固件链接器中检查 libm、RAM 和栈用量 |
| 未使能功率级 | 测 ADC 频率、电流零点、母线标定与电角度；检查计数递增、gate 禁止和中性输出的实际生效顺序 |
| 板上闭环 | 验证硬件故障关断、漏采样关断、各相符号和电压方向，再用该机允许的低电流给定观察跟踪与最坏时延 |

早期版本的五个 C 源分别以 Cortex-M4、ESP32-S3 Xtensa、RISC-V RV32IMAC 工具链编译成对象。上面的 ESP-IDF 组件清单还用于 ESP32-S3 最小应用，实际链接并生成了 ELF 和固件镜像。STM32F411 的 CMSIS 临界区片段通过设备头文件编译。板级 PWM、ADC 与故障联动、其余 MCU 工程和 RTOS 最坏时延需要在目标环境验收。[验证记录](../VERIFICATION.md)
