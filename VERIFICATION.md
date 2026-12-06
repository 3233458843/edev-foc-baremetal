# Verification

## 单相数字霍尔换相

- PASS — Windows MinGW-w64 GCC 13.1 Release。通用配置 16/16 项 CTest，专用单相配置（`EDEV_FOC_SINGLE_HALL_ONLY=ON`，Shell 开启）4/4 项。包含换相极性与反相、初始电平及毛刺、给定斜坡、首次与运行边沿超时、现有保护、PORT 示例和交互回放。
- PASS — GNU Arm Embedded GCC 10.3.1、Cortex-M0+、Thumb、软浮点、C99、`-Os -flto -fno-math-errno`、newlib-nano、函数/数据节回收。模拟 PORT 链接调用 init、step、start、绕组给定和 supervise。单相专用核心的 text/data/bss 为 17388/124/592 B，连入完整 Shell 并调用 init、feed 和 refresh 时为 31779/124/1880 B。Flash 估算采用 text + data。该探针使用模拟输入，未包含 PY32 启动代码、板级 SDK 或栈，未烧录。
- NOT RUN — 板上换相延时、死区、不同静止角度下起动和故障到栅极关断的时序需实测。[PY32 接入步骤](docs/single-hall.md)

## 2026-12-06 · 基础保护与恢复

- PASS — Windows MinGW-w64 GCC 13.1、C99 Release、CMake/Ninja。启用 Shell 的构建通过 12/12 项 CTest。关闭 Shell 的独立构建通过 5/5 项。可按 [使用手册](docs/usage.md) 构建并重跑。
- PASS — 三相和两相步进的主机 PORT 示例验证启动前样本过期、独立计时器超时后硬件模型先封锁、原因上报及清除后的新鲜采样要求。温控回放验证 2 A → 1 A、冷却保持 1 A、过温拒绝清除、恢复后显式启动。
- PASS — 故障并发、关断失败重试、温度读数无效及过期、时间回绕、慢监测停摆、不同绕组独立发热、长热时间常数与临界过载、关断后余热及整组参数冲突均有主机回归。
- PASS — 使用 GNU Arm Embedded 10.3.1（Cortex-M4，Thumb，FPv4-SP-D16，hard float）与 Xtensa ESP32-S3 GCC 15.2.0，分别将三个核心源、两个控制台源和独立 Shell 源按 C99、`-O2 -Wall -Wextra -Wpedantic -Werror` 编译成六个目标对象。
- NOT RUN — 本次没有目标板与功率级。ADC 至 PWM 锁存的最坏时延、栅极实际关闭时间、热参数与电流标定需按[板上验收步骤](docs/protection.md)测量。

## 2026-12-01 · 中文手册示例

- Windows / MinGW-w64 GCC 13.1，在空构建目录按手册配置 CMake/Ninja，7 项 CTest 全部通过。
- 从手册抽取初始化、采样、启动、控制台绑定的 C 片段，链接真实库与模拟端口。检查 init 后处于关断、无样本时拒绝启动、有效反馈后可成功启动。
- STM32F4 的 CMSIS 临界区示例在 STM32F411xE 设备头及 Cortex-M4 编译选项下通过编译。两个 FOC 核心源、两个控制台源和独立 Shell 核心（共五个源文件）分别编译为 Cortex-M4、ESP32-S3 Xtensa 及 RV32IMAC 对象。
- 将平台指南的 ESP-IDF 组件清单放入 ESP32-S3 最小应用，运行 `idf.py build` 生成应用 ELF、BIN 和 bootloader。构建中将 Shell 科学计数法的十进制指数改为可覆盖归一化范围的 `int8_t`，通过 SDK 默认的格式化截断检查。未烧录或接电机运行。

## 已执行

- 主机 C99/Ninja 构建：通过。
- CTest：7/7 通过，包括三相回归、两相步进和参数校验、简化控制台、两种拓扑 Shell 集成、两种主机演示。
- `test_console` 覆盖一次初始化、重复初始化拒绝、参数暂存、停止后提交、两相状态面板以及 UART 输出不在临界区内；`test_baremetal` 覆盖编译宏默认值、参数校验和运行状态下拒绝改参。

## 交叉编译

核心和 Shell 组件可用 `arm-none-eabi-gcc` 编译为 Cortex-M4 对象；目标工程需要自行提供启动文件、libc/math 配置和板级回调。Shell 可按产品需要完全省略。

## 板级验收清单

1. 校验 ADC 三相 Clarke 输入或两相绕组电流的极性和比例。
2. 确认电角度单位为弧度，范围为 ±2π，采样与 PWM 更新同步。
3. 验证 `gate(false)` 在硬件故障和通信丢失时仍能关断功率级。
4. 在限流、欠压、过压、非法采样和 PWM 回调失败场景检查 FAULT/CLEANUP 状态。
5. 先空载低压运行，再逐步提高母线电压和电流限值。
