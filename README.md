# FeRamDisk: 基于 STM32G431 的铁电存储 U 盘

![Rust](https://img.shields.io/badge/Lang-Rust-orange.svg)
![STM32](https://img.shields.io/badge/MCU-STM32G431-blue.svg)
![Embassy](https://img.shields.io/badge/Framework-Embassy-brightgreen.svg)
![KiCad](https://img.shields.io/badge/Hardware-KiCad-yellow.svg)

## 项目概述

FeRamDisk 是一款基于 **STM32G431CB** 主控与 4 片 **MB85RS256**（单片 32 KiB，总物理容量 128 KiB）铁电随机存取存储器（FeRAM）的高可靠冷存储 U 盘。

固件使用 Rust 与 Embassy 异步框架编写，支持复合 USB 协议栈（MSC + DFU 1.1 Runtime），提供免拆壳固件升级、任意拆焊乱序自愈与掉电安全原子写入保护，适合长期可靠保存小体积关键数据。

![FeRamDisk PCB](docs/FeRamDisk_PCB.jpg)

## 快速上手

```bash
cd firmware

# 1. 编译默认 Release 固件（hardware + atomic-wal）
cargo build --release

# 2. 编译只读封存/救援固件（禁止一切主机写入）
cargo build --release --features read-only

# 3. 编译带 RTT 调试日志的固件
cargo build --release --features rtt-log

# 4. 关闭日志层直通模式（暴露 126 KiB）
cargo build --release --no-default-features --features hardware

# 5. 在主机运行全栈测试（含 FeRAM 驱动、24 种芯片排列自组装、WAL 断电恢复、USB MSC 端到端）
cargo test --no-default-features --features atomic-wal --target x86_64-pc-windows-msvc

# 6. 通过 probe-rs 烧录运行
cargo run --release
```

## 项目构成

- `enclosure/`：FreeCAD 外壳制造文件。
- `hardware/`：KiCad 原理图、PCB 与制造文件。
- `firmware/src/`：
  - `main.rs`：启动自检、挂载、WAL 恢复、空盘建卷、LED 指示与 USB MSC 入口。
  - `board.rs`：STM32G431 时钟（170 MHz + HSI48）、SPI1 DMA（10.625 MHz）、4 路 CS、`PB12` LED 与 96-bit UID。
  - `usb.rs` & `usb_compat.rs`：`embassy-usb 0.7` 复合设备（MSC + DFU 1.1 Runtime + MSOS 2.0 WinUSB）及 `embassy-stm32 0.6` 驱动桥接（含上游 STALL 清除修复与真机 `DPPU` 断开）。
  - `dfu_boot.rs`：基于 `.uninit` 魔数 + `SCB::sys_reset()` + `#[cortex_m_rt::pre_init]` 的纯净态原厂 ROM DFU（`0x1FFF_0000`）跳转模块。
  - `driver/feram.rs`：`embedded-hal-async` 多片 FeRAM 驱动与取消安全 `CsGuard`。
  - `storage/`：`BlockDevice` 契约、`array.rs`（自组装尾部标签阵列）、`atomic.rs`（FS 无关单字节 WAL）、`fat12.rs`（仅空盘建卷）。
- `firmware/tests/`：覆盖驱动、阵列容灾、原子 WAL 与 `embassy-usb` 全链路的主机端测试套件。
