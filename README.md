# NativeEmmc (MediaTek MT6768 MSDC0)

English | [简体中文](README.zh-CN.md)

Native XNU IOKit eMMC 5.1 block driver for MediaTek MT6768 (`merlinx`, Xiaomi Redmi Note 9), integrated into [UniXNU-merlinx](https://github.com/Dracen-W/UniXNU-merlinx).

## Current Status (Hardware-Verified)

- **iOS 16.7.16 (`20H392`)**: Hardware-verified through Step 3c — 8-bit DDR eMMC 5.1, DMA ~41.2 MB/s (PIO ~34.4 MB/s), mounts OS, SystemOS cryptex, and persistent Data cleanly. Includes Phase 1 idle clock gating & QoS-aware spin budget (`e6539a9`, `49ceb7c`, `7f13a32`) and fast-boot `pollPause()` fix (`5f489a0`).
- **iPadOS 17.7.11 (`21H461`)**: Confirmed working on hardware (boots root/SystemOS/Data via MSDC0 DMA/PIO), preserved as legacy baseline.

## Power Management, QoS Hints & Fast-Boot Polling (`e6539a9`..`5f489a0`)

- **Idle Clock Gating**: When `CONFIG_XNU_DW_EMMC_PM_CLK_GATE=1` (default), the controller automatically gates MSDC0 clocks after `CONFIG_XNU_DW_EMMC_PM_IDLE_MS` (`50 ms`) of inactivity and wakes transparently on the next I/O request.
- **QoS-Aware Spin Budget**: Calls the optional weak symbol `merlinx_dvfs_current_qos_tier()` provided by the board DVFS layer to adapt its short spin-poll budget (`CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS`, default `128`) between foreground UI/boot page-ins and background I/O.
- **No `IOSleep(1)` Under `gControllerLock` (`5f489a0`)**: `pollPause()` intentionally avoids `IOSleep(1)` while holding `gControllerLock`. Under XNU timer coalescing, a `1 ms` sleep stretches to several milliseconds and stalls serialized boot/app page-ins (which previously regressed iOS 16 boot time from ~179 s to ~361 s).

## Unified Configuration (`CONFIG_XNU_DW_NATIVEEMMC_*` / `CONFIG_XNU_DW_EMMC_PM_*`)

This repository ships a single unified core (`NativeEmmc.cpp`) with no OS-specific branches.
See [`configs/example.config`](configs/example.config) for all supported parameters (values left blank by default).
When built inside `UniXNU-merlinx`, SoC/board/OS configs (`mt6768.config` -> `merlinx_defconfig` -> `merlinx-iOS16.7.config`) override these keys at compile time via `-DCONFIG_XNU_DW_*`:

| Key | Purpose | Default |
| --- | --- | --- |
| `CONFIG_XNU_DW_NATIVEEMMC_OS_UUID` | APFS OS volume UUID (falls back to `CONFIG_XNU_DW_APFS_OS_UUID`) | iPadOS 17.7.11 UUID |
| `CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID` | APFS SystemOS volume UUID (falls back to `CONFIG_XNU_DW_APFS_SYSTEMOS_UUID`) | iPadOS 17.7.11 UUID |
| `CONFIG_XNU_DW_NATIVEEMMC_EXTRA_OS_UUID` | Optional secondary OS volume UUID | unset |
| `CONFIG_XNU_DW_NATIVEEMMC_EXTRA_SYSTEMOS_UUID` | Optional secondary SystemOS volume UUID | unset |
| `CONFIG_XNU_DW_NATIVEEMMC_TRANSFER_BLOCKS` | Max 512 B blocks per transfer | `2048` (1 MiB) |
| `CONFIG_XNU_DW_NATIVEEMMC_SPIN_POLLS` | Maximum spin-poll iterations before `IODelay` fallback | `4096` |
| `CONFIG_XNU_DW_NATIVEEMMC_USERDATA_LBA` | Userdata partition start LBA | `20332544` |
| `CONFIG_XNU_DW_NATIVEEMMC_USERDATA_BYTES` | Userdata partition size in bytes | `114597789696` |
| `CONFIG_XNU_DW_EMMC_PM_CLK_GATE` | Enable MSDC0 idle clock gating (`0`/`1`) | `1` |
| `CONFIG_XNU_DW_EMMC_PM_IDLE_MS` | Idle timeout before gating MSDC0 clock (ms) | `50` |
| `CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS` | Active/UI QoS spin-poll budget before backing off | `128` |
