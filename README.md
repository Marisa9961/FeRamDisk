# FeRamDisk: 基于 STM32G431 的铁电存储 U 盘

![Rust](https://img.shields.io/badge/Lang-Rust-orange.svg)
![STM32](https://img.shields.io/badge/MCU-STM32G431-blue.svg)
![Embassy](https://img.shields.io/badge/Framework-Embassy-brightgreen.svg)
![KiCad](https://img.shields.io/badge/Hardware-KiCad-yellow.svg)

## 项目概述

FeRamDisk 是一款基于 **STM32G431CB** 主控与 4 片 **MB85RS256**（单片 32 KiB，总物理容量 128 KiB）铁电随机存取存储器（FeRAM）的高可靠冷存储 U 盘。

## 核心架构特性（v0.2 重构版）

1. **官方 `embassy-usb 0.7` 复合 USB 协议栈（MSC + DFU 1.1 Runtime）**：
   - Interface 0：官方 `embassy_usb::class::msc::device::MscClass`，内置 **4 KiB（8 扇区）双缓冲流水线**（USB 传输与 SPI/缓存读写并行重叠）、规范 `INQUIRY` VPD（`0x00`/`0x80`/`0x83`）、96-bit 硬件 UID 派生的 **24 位合法十六进制序列号**、以及正确的 `START STOP UNIT` 弹出后自动拉低 `DPPU` 断开总线（彻底解决 Windows 安全移除卡死）。
   - Interface 1：官方 `embassy_usb::class::dfu::device::app_mode`（DFU 1.1 Runtime）+ 函数级 **MSOS 2.0 WinUSB** 免驱描述符。收到 `DFU_DETACH` 后自动刷盘、安全断开 USB，经 `SCB::sys_reset()` 与 `#[cortex_m_rt::pre_init]` 在纯净复位态跳转至 STM32G431 原厂 ROM USB DFU（`0x1FFF_0000`，`0483:DF11`，支持无晶振 HSI48），**免拆壳、零变砖风险、全程不触碰外部 FeRAM**。
2. **长期冷存储自组装阵列（`ChipArray`）**：
   - 采用 **Linear 零偏移布局**（逻辑 LBA 0 直接对应 Chip 0 的物理地址 `0x0000`），每片仅在**尾部最后 512 字节**保存 A/B 双副本自描述 `ChipLabel`（含 128-bit `volume_uuid`、16 字节人类可读 ASCII 卷备注名、`chip_index`/`total_chips`、单调 `generation`、预留 `timestamp_unix` 与 CRC32）。
   - **任意拆焊乱序自愈**：4 片芯片按任意 $4!=24$ 种顺序焊到新板子上，上电自动重排恢复。
   - **异常只读救援**：仅 1 片标签全毁时自动排除推导序号并强制以**只读（Write Protected）**挂载；混入异盘芯片或未贴标签的非空介质**绝不静默格式化**。
3. **文件系统无关的单字节原子 WAL + 12 KiB 两级 SRAM 写穿缓存（`AtomicBlockStore` + `CachedBlockStore`）**：
   - 预留逻辑阵列末尾 2 扇区，采用独立偏移 16 的单字节提交标志，单次扇区写仅需 5 次 SPI 事务，保护含 MBR/VBR/FAT/子目录在内的全部逻辑扇区，可用容量 **125 KiB（250 扇区）**。
   - **12 KiB 两级写穿缓存（`block-cache` 特性默认启用）**：4 KiB（8 扇区 `LBA 0..8`）常驻钉死区（启动单次 4 KiB SPI DMA 突发预热 MBR/VBR/FAT1/FAT2/根目录，绝不被大文件顺序读挤出）+ 8 KiB（16 扇区）LRU 池 + 顺序 3 扇区预取 + 写穿（不破坏断电一致性）+ 同内容写去重跳过。
   - 首次建卷仅在**100% 全空裸片**上初始化 FAT12，绝不覆写用户自定义分区。
4. **纯异步硬件无关驱动（`FeRamBank`）**：
   - 基于 `embedded-hal-async::spi::SpiBus` + RAII `CsGuard`（异步取消安全防总线冲突），启动时执行 4 字节 `RDID` + 非破坏性 `WREN/RDSR/WRDI` 探活（兼容 `MB85RS256A`/`MB85RS256B`），并配合 `PB12` LED 故障闪码指示。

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

# 5. 在主机运行全栈测试（含 FeRAM 驱动、24 种芯片排列自组装、WAL 断电恢复、12 KiB 缓存与预取、USB MSC/DFU 端到端）
cargo test --no-default-features --features atomic-wal,block-cache --target x86_64-pc-windows-msvc

# 6. 通过 probe-rs 烧录运行
cargo run --release
```

## USB 免拆壳固件升级（DFU）

固件默认暴露 USB 复合设备（Interface 0: MSC U 盘 + Interface 1: DFU 1.1 Runtime，Windows 通过 MSOS 2.0 自动绑定 WinUSB）：

```bash
# 1. 编译固件并生成纯二进制 .bin（需安装 cargo-binutils 或 arm-none-eabi-objcopy）
cd firmware
cargo build --release
rust-objcopy -O binary target/thumbv7em-none-eabihf/release/feramdisk-firmware feramdisk.bin

# 2. 发送 DFU_DETACH 触发设备自动刷盘并重启进入 STM32G431 原厂 ROM DFU (0483:DF11)
dfu-util -d 1209:0001 -e

# 3. 通过原厂 ROM USB DFU 刷写新固件并自动重启（也可使用 STM32CubeProgrammer GUI）
dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D feramdisk.bin
```

> **安全说明**：整个 DFU 升级仅擦写 STM32G431 内部 Flash，绝不触碰外部 4 片 FeRAM；即使刷机中途断电，短接 PCB 上的 `JP2 (BOOT0)` 并触发 `JP1 (RESET)` 即可随时重新进入原厂 ROM DFU 救活。

## 项目构成

- `hardware/`：KiCad 原理图、PCB 与制造文件。
- `firmware/src/`：
  - `main.rs`：启动自检、挂载、WAL 恢复、空盘建卷、LED 指示与 USB MSC 入口。
  - `board.rs`：STM32G431 时钟（170 MHz + HSI48）、SPI1 DMA（10.625 MHz）、4 路 CS、`PB12` LED 与 96-bit UID。
  - `usb.rs` & `usb_compat.rs`：`embassy-usb 0.7` 复合设备（MSC + DFU 1.1 Runtime + MSOS 2.0 WinUSB）及 `embassy-stm32 0.6` 驱动桥接（含上游 STALL 清除修复与真机 `DPPU` 断开）。
  - `dfu_boot.rs`：基于 `.uninit` 魔数 + `SCB::sys_reset()` + `#[cortex_m_rt::pre_init]` 的纯净态原厂 ROM DFU（`0x1FFF_0000`）跳转模块。
  - `driver/feram.rs`：`embedded-hal-async` 多片 FeRAM 驱动与取消安全 `CsGuard`。
  - `storage/`：`BlockDevice` 契约、`array.rs`（自组装尾部标签阵列）、`atomic.rs`（FS 无关单字节 WAL）、`cache.rs`（12 KiB 两级写穿缓存与顺序预取）、`fat12.rs`（仅空盘建卷）。
- `firmware/tests/`：覆盖驱动、阵列容灾、原子 WAL 与 `embassy-usb` 全链路的主机端测试套件。
