# NativeEmmc（MediaTek MT6768 MSDC0 原生 eMMC 驱动）

[English](README.md) | 简体中文

面向 MediaTek MT6768（小米 Redmi Note 9 `merlinx`）的原生 XNU IOKit eMMC 5.1 块设备驱动，作为子模块集成在 [UniXNU-merlinx](https://github.com/Dracen-W/UniXNU-merlinx) 中。

## 当前状态（已真机验证）

- **iOS 16.7.16（`20H392`）**：已通过 Step 3c 全量真机验证——8-bit DDR eMMC 5.1，DMA 约 41.2 MB/s（PIO 约 34.4 MB/s），正常挂载 OS、SystemOS cryptex 与持久化 Data 卷；已合入 Phase 1 空闲时钟门控与 QoS 感知自旋预算（`e6539a9`、`49ceb7c`、`7f13a32`）以及去 `IOSleep(1)` 快速启动修复（`5f489a0`）。
- **iPadOS 17.7.11（`21H461`）**：已真机验证可启动 root/SystemOS/Data，作为早期基线保留。

## 电源管理、QoS 提示与快速启动轮询设计（`e6539a9`..`5f489a0`）

- **空闲时钟门控**：开启 `CONFIG_XNU_DW_EMMC_PM_CLK_GATE=1`（默认）后，控制器在空闲超过 `CONFIG_XNU_DW_EMMC_PM_IDLE_MS`（`50 ms`）时自动门控 MSDC0 时钟，并在下一次 I/O 请求到来时透明唤醒。
- **QoS 感知自旋预算**：通过弱符号 `merlinx_dvfs_current_qos_tier()` 读取板级 DVFS 层的当前 QoS 等级，在前台 UI / 启动换页与后台 I/O 之间动态调节短自旋预算（`CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS`，默认 `128`）。
- **持锁禁止 `IOSleep(1)`（`5f489a0`）**：`pollPause()` 在持有 `gControllerLock` 时严禁调用 `IOSleep(1)`。受 XNU 定时器合并（timer coalescing）影响，1 ms 睡眠会被拉长至数毫秒，进而把开机与应用启动期间的密集 page-in 串行拖慢（此前曾导致 iOS 16 开机从 ~179 s 退化至 ~361 s）。

## 统一配置项（`CONFIG_XNU_DW_NATIVEEMMC_*` / `CONFIG_XNU_DW_EMMC_PM_*`）

本仓库仅维护单一核心源码（`NativeEmmc.cpp`），不按 OS 分叉。完整空白参数模板见 [`configs/example.config`](configs/example.config)。在 `UniXNU-merlinx` 中构建时，SoC / 板级 / OS 配置片段（`mt6768.config` → `merlinx_defconfig` → `merlinx-iOS16.7.config`）会通过 `-DCONFIG_XNU_DW_*` 注入覆盖：

| 配置项 | 说明 | 默认值 |
| --- | --- | --- |
| `CONFIG_XNU_DW_NATIVEEMMC_OS_UUID` | APFS OS 卷 UUID（未设时回退至 `CONFIG_XNU_DW_APFS_OS_UUID`） | iPadOS 17.7.11 UUID |
| `CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID` | APFS SystemOS 卷 UUID（未设时回退至 `CONFIG_XNU_DW_APFS_SYSTEMOS_UUID`） | iPadOS 17.7.11 UUID |
| `CONFIG_XNU_DW_NATIVEEMMC_EXTRA_OS_UUID` | 可选第二 OS 卷 UUID | 未设置 |
| `CONFIG_XNU_DW_NATIVEEMMC_EXTRA_SYSTEMOS_UUID` | 可选第二 SystemOS 卷 UUID | 未设置 |
| `CONFIG_XNU_DW_NATIVEEMMC_TRANSFER_BLOCKS` | 单次传输最大 512 B 扇区数 | `2048`（1 MiB） |
| `CONFIG_XNU_DW_NATIVEEMMC_SPIN_POLLS` | 回退至 `IODelay` 前的最大自旋次数 | `4096` |
| `CONFIG_XNU_DW_NATIVEEMMC_USERDATA_LBA` | Userdata 分区起始 LBA | `20332544` |
| `CONFIG_XNU_DW_NATIVEEMMC_USERDATA_BYTES` | Userdata 分区字节大小 | `114597789696` |
| `CONFIG_XNU_DW_EMMC_PM_CLK_GATE` | 是否启用 MSDC0 空闲时钟门控（`0`/`1`） | `1` |
| `CONFIG_XNU_DW_EMMC_PM_IDLE_MS` | 触发 MSDC0 时钟门控的空闲阈值（ms） | `50` |
| `CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS` | 活跃 / UI QoS 场景下的自旋预算 | `128` |
