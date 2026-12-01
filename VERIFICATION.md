# Verification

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
