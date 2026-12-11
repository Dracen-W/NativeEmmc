// SPDX-License-Identifier: BSD-2-Clause-Patent
// MediaTek MT6768 MSDC/eMMC bring-up for the Xiaomi Redmi Note 9 (merlinx).
//
// The first milestone was a deliberately read-only and passive probe: it maps
// the controller UEFI left running and issues one CMD17 against the iPadOS
// userdata partition. Root mode now publishes the OS and SystemOS windows as
// read-only block devices. Nothing is reset, initialized, tuned or written.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
extern "C" void flush_dcache64(addr64_t addr, unsigned count, int phys);
#include <IOKit/IOBSD.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <sys/param.h>
#include <sys/types.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/libkern.h>
#include <libkern/crypto/sha2.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <kern/debug.h>

extern "C" __attribute__((weak)) void native_gop_text(unsigned int line, const char *text);
extern "C" __attribute__((weak)) void native_musb_log_printf(const char *fmt, ...);
extern "C" __attribute__((weak)) IOReturn armcpu_spi_attach(
    uint32_t intid, bool edge, void (*handler)(void *), void *context,
    uint32_t *readbackOut, uint64_t *routerOut);
extern "C" volatile uint32_t native_emmc_probe_calls;
extern "C" volatile uint32_t native_emmc_matched;
extern "C" volatile uint32_t native_emmc_probe_requested;

extern "C" {
volatile uint32_t native_emmc_probe_calls = 0;
volatile uint32_t native_emmc_matched = 0;
volatile uint32_t native_emmc_probe_requested = 0;
volatile uint32_t native_emmc_blocks_published = 0;
volatile uint64_t native_emmc_block_reads = 0;
volatile uint64_t native_emmc_block_failures = 0;
volatile uint64_t native_emmc_blocks_read_total = 0;
volatile uint64_t native_emmc_read_us_total = 0;
}

namespace {

constexpr uint64_t kMsdcBase = 0x11230000ULL;
constexpr uint64_t kMsdcTop = 0x11CD0000ULL;
constexpr uint64_t kMsdcSize = 0x1000ULL;

constexpr uint32_t MSDC_CFG = 0x000;
constexpr uint32_t MSDC_PS = 0x008;
constexpr uint32_t MSDC_INT = 0x00c;
constexpr uint32_t MSDC_INTEN = 0x010;
constexpr uint32_t MSDC_FIFOCS = 0x014;
constexpr uint32_t MSDC_RXDATA = 0x01c;
constexpr uint32_t SDC_CFG = 0x030;
constexpr uint32_t SDC_CMD = 0x034;
constexpr uint32_t SDC_ARG = 0x038;
constexpr uint32_t SDC_STS = 0x03c;
constexpr uint32_t SDC_RESP0 = 0x040;
constexpr uint32_t SDC_BLK_NUM = 0x050;
constexpr uint32_t SDC_CSTS = 0x058;
constexpr uint32_t EMMC_CFG0 = 0x070;
constexpr uint32_t MSDC_DMA_SA = 0x090;
constexpr uint32_t MSDC_DMA_CTRL = 0x098;
constexpr uint32_t MSDC_DMA_CFG = 0x09c;
constexpr uint32_t MSDC_DMA_LEN = 0x0a8;

constexpr uint32_t MSDC_CFG_CKSTB = 1U << 7;
constexpr uint32_t MSDC_CFG_CKDIV_SHIFT = 8;
constexpr uint32_t MSDC_CFG_CKDIV_MASK = 0xfffU << MSDC_CFG_CKDIV_SHIFT;
constexpr uint32_t MSDC_CFG_CKMOD_SHIFT = 20;
constexpr uint32_t MSDC_CFG_CKMOD_MASK = 3U << MSDC_CFG_CKMOD_SHIFT;
constexpr uint32_t MSDC_CFG_HS400_CK_MODE = 1U << 22;

// MT6768 eMMC 5.0/5.1 & msdc0_top (0x11CD0000) HS200/HS400 tuning registers.
constexpr uint32_t MSDC_PATCH_BIT2 = 0x0b8;
constexpr uint32_t MSDC_PATCH_BIT2_CFGCRCSTS = 1U << 28;

constexpr uint32_t EMMC50_CFG0 = 0x208;
constexpr uint32_t EMMC50_CFG_PADCMD_LATCHCK = 1U << 0;
constexpr uint32_t EMMC50_CFG_CFCSTS_SEL = 1U << 4;
constexpr uint32_t EMMC50_CFG_CMD_RESP_SEL = 1U << 9;
constexpr uint32_t EMMC50_CFG3 = 0x220;
constexpr uint32_t EMMC50_CFG3_OUTS_WR_MASK = 0x1fU;

constexpr uint32_t EMMC_TOP_CONTROL = 0x00;
constexpr uint32_t EMMC_TOP_CMD = 0x04;
constexpr uint32_t EMMC50_PAD_DS_TUNE = 0x0c;

constexpr uint32_t TOP_DELAY_EN = 1U << 1;
constexpr uint32_t TOP_PAD_DAT_RD_RXDLY_SHIFT = 7;
constexpr uint32_t TOP_PAD_DAT_RD_RXDLY_MASK = 0x1fU << TOP_PAD_DAT_RD_RXDLY_SHIFT;
constexpr uint32_t TOP_PAD_DAT_RD_RXDLY_SEL = 1U << 13;
constexpr uint32_t TOP_SDC_RX_ENH_EN = 1U << 15;

// MT6768 MSDC0 GIC SPI 100 (INTID 132, active-LOW -> intpol word 3 bit 4 @ 0x0C53A65C).
constexpr uint64_t kIntpolPageBase = 0x0C53A000ULL;
constexpr uint64_t kIntpolPageBytes = 0x1000ULL;
constexpr uint32_t kIntpolMsdc0Offset = 0x65cU;
constexpr uint32_t kIntpolMsdc0Mask = 1U << 4;
constexpr uint32_t kMsdc0SpiIntid = 132U;

constexpr uint32_t TOP_PAD_CMD_RXDLY_SHIFT = 5;
constexpr uint32_t TOP_PAD_CMD_RXDLY_MASK = 0x1fU << TOP_PAD_CMD_RXDLY_SHIFT;
constexpr uint32_t TOP_PAD_CMD_RD_RXDLY_SEL = 1U << 11;

constexpr uint32_t PAD_DS_DLY_SEL = 1U << 16;
constexpr uint32_t PAD_DS_DLY1_SHIFT = 10;
constexpr uint32_t PAD_DS_DLY3_MASK = 0x1fU;
// Board-calibrated hs400-ds-delay from merlinx.dts (PAD_DS_DLY_SEL=1, DLY1=10, DLY3=20).
constexpr uint32_t kMerlinxHs400DsDelay = 0x12814U;

constexpr uint32_t SDC_CFG_DTOC_SHIFT = 24;
constexpr uint32_t SDC_CFG_DTOC_MASK = 0xffU << SDC_CFG_DTOC_SHIFT;

constexpr uint32_t MSDC_DMA_CTRL_START = 1U << 0;
constexpr uint32_t MSDC_DMA_CTRL_STOP = 1U << 1;
constexpr uint32_t MSDC_DMA_CTRL_LASTBUF = 1U << 10;
constexpr uint32_t MSDC_DMA_CTRL_BRUSTSZ_64B = 6U << 12;
constexpr uint32_t MSDC_DMA_CFG_STS = 1U << 0;

constexpr uint32_t kDmaMaxBlocks = 512; // 256 KiB physically contiguous <4 GiB buffer
constexpr uint32_t kDmaMaxBytes = kDmaMaxBlocks * 512;

constexpr uint32_t MSDC_CFG_MODE = 1U << 0;
constexpr uint32_t MSDC_CFG_CKPDN = 1U << 1;
constexpr uint32_t MSDC_CFG_RST = 1U << 2;
constexpr uint32_t MSDC_CFG_PIO = 1U << 3;
constexpr uint32_t MSDC_INT_CMDRDY = 1U << 8;
constexpr uint32_t MSDC_INT_CMDTMO = 1U << 9;
constexpr uint32_t MSDC_INT_CMDCRCERR = 1U << 10;
constexpr uint32_t MSDC_INT_XFER_COMPL = 1U << 12;
constexpr uint32_t MSDC_INT_DATTMO = 1U << 14;
constexpr uint32_t MSDC_INT_DATCRCERR = 1U << 15;
constexpr uint32_t MSDC_INT_ERROR = MSDC_INT_CMDTMO | MSDC_INT_CMDCRCERR |
                                    MSDC_INT_DATTMO | MSDC_INT_DATCRCERR;
constexpr uint32_t MSDC_FIFOCS_CLR = 1U << 31;
constexpr uint32_t MSDC_FIFOCS_RX_MASK = 0xff;
constexpr uint32_t SDC_CMD_RSP_TYPE_SHIFT = 7;
constexpr uint32_t SDC_CMD_SINGLE_BLK = 1U << 11;
constexpr uint32_t SDC_CMD_MULTIPLE_BLK = 1U << 12;
constexpr uint32_t SDC_CMD_STOP_CMD = 1U << 14;
constexpr uint32_t SDC_CMD_BLK_SIZE_SHIFT = 16;
constexpr uint32_t SDC_STS_BUSY = 1U << 0;
constexpr uint32_t MSDC_PS_DAT0 = 1U << 16;
constexpr uint32_t SDC_CFG_BUSWIDTH_SHIFT = 16;
constexpr uint32_t SDC_CFG_BUSWIDTH_MASK = 3U << SDC_CFG_BUSWIDTH_SHIFT;

// JEDEC eMMC R1 response error bits (Linux include/linux/mmc/mmc.h).
constexpr uint32_t kR1ErrorMask = 0xFDF9A080U;

// Unified CONFIG_XNU_DW_NATIVEEMMC_* defaults (overridden by board/OS config at build time).
#ifndef CONFIG_XNU_DW_NATIVEEMMC_TRANSFER_BLOCKS
#define CONFIG_XNU_DW_NATIVEEMMC_TRANSFER_BLOCKS 2048
#endif
#ifndef CONFIG_XNU_DW_NATIVEEMMC_SPIN_POLLS
#define CONFIG_XNU_DW_NATIVEEMMC_SPIN_POLLS 4096
#endif
#ifndef CONFIG_XNU_DW_NATIVEEMMC_USERDATA_LBA
#define CONFIG_XNU_DW_NATIVEEMMC_USERDATA_LBA 20332544ULL
#endif
#ifndef CONFIG_XNU_DW_NATIVEEMMC_USERDATA_BYTES
#define CONFIG_XNU_DW_NATIVEEMMC_USERDATA_BYTES 114597789696ULL
#endif
#ifndef CONFIG_XNU_DW_NATIVEEMMC_OS_UUID
#ifdef CONFIG_XNU_DW_APFS_OS_UUID
#define CONFIG_XNU_DW_NATIVEEMMC_OS_UUID CONFIG_XNU_DW_APFS_OS_UUID
#else
#define CONFIG_XNU_DW_NATIVEEMMC_OS_UUID "04769D26-2CA0-4825-B443-E2E5F88300F2"
#endif
#endif
#ifndef CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID
#ifdef CONFIG_XNU_DW_APFS_SYSTEMOS_UUID
#define CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID CONFIG_XNU_DW_APFS_SYSTEMOS_UUID
#else
#define CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID "8846FE78-2910-4297-AF97-D59BB6F8FC16"
#endif
#endif

constexpr uint32_t kBlockSize = 512;
constexpr uint32_t kTransferBlocks = CONFIG_XNU_DW_NATIVEEMMC_TRANSFER_BLOCKS;
constexpr uint32_t kTransferBytes = kTransferBlocks * kBlockSize;
constexpr unsigned kSpinPolls = CONFIG_XNU_DW_NATIVEEMMC_SPIN_POLLS;
constexpr unsigned kMaxPolls = 1000000;
// p45 starts at 20332544 512-byte sectors in the eMMC user area. The root
// manifest is at the beginning of the OS userdata image.
constexpr uint64_t kUserdataLba = CONFIG_XNU_DW_NATIVEEMMC_USERDATA_LBA;
constexpr uint64_t kUserdataBytes = CONFIG_XNU_DW_NATIVEEMMC_USERDATA_BYTES;

static inline uint32_t read32(uintptr_t base, uint32_t offset)
{
  return *reinterpret_cast<volatile uint32_t *>(base + offset);
}

static inline void write32(uintptr_t base, uint32_t offset, uint32_t value)
{
  *reinterpret_cast<volatile uint32_t *>(base + offset) = value;
}

static inline uint64_t emmcNowUs()
{
  uint64_t now = 0, ns = 0;
  clock_get_uptime(&now);
  absolutetime_to_nanoseconds(now, &ns);
  return ns / 1000ULL;
}

#ifndef CONFIG_XNU_DW_EMMC_PM_CLK_GATE
#define CONFIG_XNU_DW_EMMC_PM_CLK_GATE 1
#endif
#ifndef CONFIG_XNU_DW_EMMC_PM_IDLE_MS
#define CONFIG_XNU_DW_EMMC_PM_IDLE_MS 50
#endif
#ifndef CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS
#define CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS 128
#endif

extern "C" int merlinx_dvfs_current_qos_tier(void) __attribute__((weak));

static volatile uint32_t gEmmcActiveSpinBudget = CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS;
static volatile uint32_t gEmmcHighPrioInFlight = 0;
static volatile uint64_t gEmmcLastIoUs = 0;
static volatile bool     gEmmcClkGated = false;
static bool              gEmmcPmEnabled = (CONFIG_XNU_DW_EMMC_PM_CLK_GATE != 0);
static bool              gEmmcPmChecked = false;

static bool emmcPmEnabled()
{
  if (!gEmmcPmChecked) {
    unsigned val = gEmmcPmEnabled ? 1U : 0U;
    if (PE_parse_boot_argn("emmc-pm", &val, sizeof(val))) {
      gEmmcPmEnabled = (val != 0U);
    }
    gEmmcPmChecked = true;
  }
  return gEmmcPmEnabled;
}

static void emmcEnsureClockOn(uintptr_t base)
{
  if (!base || !gEmmcClkGated) {
    return;
  }
  write32(base, MSDC_CFG, read32(base, MSDC_CFG) | MSDC_CFG_CKPDN);
  for (unsigned i = 0; i < 10000U; ++i) {
    if ((read32(base, MSDC_CFG) & MSDC_CFG_CKSTB) != 0U) {
      break;
    }
    IODelay(1);
  }
  gEmmcClkGated = false;
}

static void emmcGateClockIfIdle(uintptr_t base)
{
  if (!base || !emmcPmEnabled() || gEmmcClkGated) {
    return;
  }
  const uint64_t now = emmcNowUs();
  const uint64_t last = __atomic_load_n(&gEmmcLastIoUs, __ATOMIC_RELAXED);
  if (last == 0ULL || now <= last) {
    return;
  }
  if ((now - last) >= static_cast<uint64_t>(CONFIG_XNU_DW_EMMC_PM_IDLE_MS) * 1000ULL) {
    write32(base, MSDC_CFG, read32(base, MSDC_CFG) & ~MSDC_CFG_CKPDN);
    gEmmcClkGated = true;
  }
}

static inline void pollPause(unsigned iteration)
{
  /* Never call IOSleep() while holding gControllerLock: XNU timer coalescing
   * stretches IOSleep(1) to several ms and stalls boot/app page-ins. */
  const unsigned spinLimit = __atomic_load_n(&gEmmcActiveSpinBudget, __ATOMIC_RELAXED);
  if (iteration < spinLimit) {
    __asm__ volatile("yield" ::: "memory");
  } else if ((iteration & 63U) == 0U) {
    IODelay(iteration < 65536U ? 1 : 10);
  } else {
    __asm__ volatile("yield" ::: "memory");
  }
}

static bool gUseDma = false;

static void resetController(uintptr_t base)
{
  write32(base, MSDC_CFG, read32(base, MSDC_CFG) | MSDC_CFG_RST);
  for (unsigned i = 0; i < 100000U && (read32(base, MSDC_CFG) & MSDC_CFG_RST); ++i) {
    IODelay(1);
  }
  write32(base, MSDC_FIFOCS, MSDC_FIFOCS_CLR);
  for (unsigned i = 0; i < 100000U && (read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_CLR); ++i) {
    IODelay(1);
  }
  write32(base, MSDC_INT, 0xffffffffU);
  uint32_t cfg = read32(base, MSDC_CFG) | MSDC_CFG_MODE;
  if (gUseDma) {
    cfg &= ~MSDC_CFG_PIO;
  } else {
    cfg |= MSDC_CFG_PIO;
  }
  write32(base, MSDC_CFG, cfg);
}

static uintptr_t mapPhys(uint64_t phys, uint64_t length, OSSharedPtr<IOMemoryMap> &keep)
{
  IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
  if (!memory) {
    return 0;
  }
  keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
  memory->release();
  return keep ? static_cast<uintptr_t>(keep->getVirtualAddress()) : 0;
}

struct Registers {
  uint32_t cfg;
  uint32_t ps;
  uint32_t intStatus;
  uint32_t fifo;
  uint32_t sdcCfg;
  uint32_t sdcSts;
  uint32_t csts;
  uint32_t emmcCfg0;
};

static Registers snapshot(uintptr_t base)
{
  Registers r;
  r.cfg = read32(base, MSDC_CFG);
  r.ps = read32(base, MSDC_PS);
  r.intStatus = read32(base, MSDC_INT);
  r.fifo = read32(base, MSDC_FIFOCS);
  r.sdcCfg = read32(base, SDC_CFG);
  r.sdcSts = read32(base, SDC_STS);
  r.csts = read32(base, SDC_CSTS);
  r.emmcCfg0 = read32(base, EMMC_CFG0);
  return r;
}

static bool waitCommand(uintptr_t base, uint32_t *status)
{
  for (unsigned i = 0; i < kMaxPolls; i++) {
    *status = read32(base, MSDC_INT);
    if (*status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR)) {
      return true;
    }
    pollPause(i);
  }
  return false;
}

static void clearStatus(uintptr_t base, uint32_t bits)
{
  if (bits) {
    write32(base, MSDC_INT, bits);
  }
}

static bool waitNotBusy(uintptr_t base, uint32_t *failure)
{
  for (unsigned i = 0; i < kMaxPolls; i++) {
    if ((read32(base, SDC_STS) & SDC_STS_BUSY) == 0) {
      return true;
    }
    pollPause(i);
  }
  if (failure) {
    *failure = 1;
  }
  return false;
}

// Issue CMD12 to terminate an open-ended or failed multi-block transfer, clear
// any residual FIFO state, and wait for the card/controller busy state to drop.
static bool stopTransfer(uintptr_t base)
{
  uint32_t status = 0;
  for (unsigned i = 0; i < kMaxPolls; i++) {
    if ((read32(base, SDC_STS) & (SDC_STS_BUSY | (SDC_STS_BUSY << 1))) == 0) {
      break;
    }
    pollPause(i);
  }
  write32(base, MSDC_INTEN, 0);
  clearStatus(base, 0xffffffffU);
  write32(base, SDC_ARG, 0);
  write32(base, SDC_CMD, 12U | (7U << SDC_CMD_RSP_TYPE_SHIFT) | SDC_CMD_STOP_CMD);
  bool cmdOk = waitCommand(base, &status) && (status & MSDC_INT_ERROR) == 0;
  clearStatus(base, status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR));
  write32(base, MSDC_FIFOCS, MSDC_FIFOCS_CLR);
  bool busyOk = waitNotBusy(base, nullptr);
  return cmdOk && busyOk;
}

// Read blocks via PIO (CMD17 for 1 block, CMD18 + CMD12 for multiple blocks),
// modeled on Linux drivers/mmc/host/mtk-sd.c msdc_pio_read().
static bool readBlocks(uintptr_t base, uint64_t lba, uint32_t blocks, uint8_t *out, uint32_t *failure)
{
  uint32_t status = 0;
  uint32_t total = blocks * kBlockSize;

  if (!blocks || !out || lba > 0xffffffffULL) {
    *failure = 1;
    return false;
  }

  // A stale FIFO or command status would be read as the new data.
  write32(base, MSDC_INTEN, 0);
  clearStatus(base, 0xffffffffU);
  write32(base, MSDC_FIFOCS, MSDC_FIFOCS_CLR);
  for (unsigned clrSpin = 0; clrSpin < 100000U && (read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_CLR); ++clrSpin) {
  }
  uint32_t pioCfg = read32(base, MSDC_CFG);
  if ((pioCfg & (MSDC_CFG_MODE | MSDC_CFG_PIO)) != (MSDC_CFG_MODE | MSDC_CFG_PIO)) {
    write32(base, MSDC_CFG, pioCfg | MSDC_CFG_MODE | MSDC_CFG_PIO);
  }

  if (!waitNotBusy(base, failure)) {
    return false;
  }

  write32(base, SDC_BLK_NUM, blocks);
  write32(base, SDC_ARG, static_cast<uint32_t>(lba));
  uint32_t command = blocks == 1 ? 17U : 18U;
  uint32_t transfer = blocks == 1 ? SDC_CMD_SINGLE_BLK : SDC_CMD_MULTIPLE_BLK;
  write32(base, SDC_CMD,
          command | (1U << SDC_CMD_RSP_TYPE_SHIFT) | transfer |
          (kBlockSize << SDC_CMD_BLK_SIZE_SHIFT));

  if (!waitCommand(base, &status)) {
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 2;
    return false;
  }
  if (status & MSDC_INT_ERROR) {
    clearStatus(base, status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR));
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 3;
    return false;
  }
  clearStatus(base, MSDC_INT_CMDRDY);

  // Verify the card's R1 status word in SDC_RESP0 before entering the data phase.
  if ((read32(base, SDC_RESP0) & kR1ErrorMask) != 0) {
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 7;
    return false;
  }

  uint32_t got = 0;
  unsigned idle = 0;
  while (got < total) {
    uint32_t available = read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_RX_MASK;
    if (available >= 4) {
      do {
        while (available >= 16 && got + 16 <= total) {
          uint32_t w0 = read32(base, MSDC_RXDATA);
          uint32_t w1 = read32(base, MSDC_RXDATA);
          uint32_t w2 = read32(base, MSDC_RXDATA);
          uint32_t w3 = read32(base, MSDC_RXDATA);
          __builtin_memcpy(out + got, &w0, 4);
          __builtin_memcpy(out + got + 4, &w1, 4);
          __builtin_memcpy(out + got + 8, &w2, 4);
          __builtin_memcpy(out + got + 12, &w3, 4);
          got += 16;
          available -= 16;
        }
        while (available >= 4 && got + 4 <= total) {
          uint32_t word = read32(base, MSDC_RXDATA);
          __builtin_memcpy(out + got, &word, sizeof(word));
          got += 4;
          available -= 4;
        }
        if (got >= total) {
          break;
        }
        available = read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_RX_MASK;
      } while (available >= 4);
      idle = 0;
      continue;
    }

    status = read32(base, MSDC_INT);
    if (status & MSDC_INT_ERROR) {
      clearStatus(base, status & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR));
      if (blocks > 1) {
        (void)stopTransfer(base);
      }
      *failure = 4;
      return false;
    }
    if (++idle > kMaxPolls) {
      if (blocks > 1) {
        (void)stopTransfer(base);
      }
      *failure = 5;
      return false;
    }
    pollPause(idle);
  }

  // Require an explicit transfer-complete indication without controller errors
  // even after all expected bytes have been drained from the RX FIFO.
  bool completed = false;
  for (unsigned i = 0; i < kMaxPolls; i++) {
    status = read32(base, MSDC_INT);
    if (status & MSDC_INT_ERROR) {
      clearStatus(base, status & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR));
      if (blocks > 1) {
        (void)stopTransfer(base);
      }
      *failure = 4;
      return false;
    }
    if (status & MSDC_INT_XFER_COMPL) {
      clearStatus(base, MSDC_INT_XFER_COMPL);
      completed = true;
      break;
    }
    pollPause(i);
  }
  if (!completed) {
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 5;
    return false;
  }

  if (blocks > 1 && !stopTransfer(base)) {
    *failure = 6;
    return false;
  }
  *failure = 0;
  return true;
}

static bool sendSwitch(uintptr_t base, uint8_t index, uint8_t value, uint32_t *respOut)
{
  uint32_t status = 0;
  if (!waitNotBusy(base, nullptr)) {
    return false;
  }
  write32(base, MSDC_INTEN, 0);
  clearStatus(base, 0xffffffffU);
  uint32_t arg = (3U << 24) | (static_cast<uint32_t>(index) << 16) | (static_cast<uint32_t>(value) << 8);
  write32(base, SDC_ARG, arg);
  write32(base, SDC_CMD, 6U | (7U << SDC_CMD_RSP_TYPE_SHIFT));
  if (!waitCommand(base, &status)) {
    return false;
  }
  clearStatus(base, status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR));
  if (status & MSDC_INT_ERROR) {
    return false;
  }
  uint32_t resp = read32(base, SDC_RESP0);
  if (respOut) {
    *respOut = resp;
  }
  if ((resp & kR1ErrorMask) != 0) {
    return false;
  }
  if (!waitNotBusy(base, nullptr)) {
    return false;
  }
  for (unsigned i = 0; i < 50000U; ++i) {
    if ((read32(base, MSDC_PS) & MSDC_PS_DAT0) != 0) {
      break;
    }
    IODelay(1);
  }
  IODelay(1000);
  return true;
}

static void setControllerBusWidth(uintptr_t base, uint32_t bwCode)
{
  uint32_t sc = read32(base, SDC_CFG);
  sc = (sc & ~SDC_CFG_BUSWIDTH_MASK) | ((bwCode & 3U) << SDC_CFG_BUSWIDTH_SHIFT);
  write32(base, SDC_CFG, sc);
  IODelay(100);
}

// Upgrade eMMC bus width from UEFI's 1-bit mode to 8-bit SDR (with 4-bit and 1-bit
// automatic fallback verified bit-for-bit against sector kUserdataLba).
static uint32_t upgradeBusWidth(uintptr_t base, uint32_t *respOut)
{
  uint32_t curCode = (read32(base, SDC_CFG) >> SDC_CFG_BUSWIDTH_SHIFT) & 3U;
  if (curCode == 2U) {
    return 8U;
  }
  uint8_t refBlock[kBlockSize] = {};
  uint8_t testBlock[kBlockSize] = {};
  uint32_t fail = 0;
  if (!readBlocks(base, kUserdataLba, 1, refBlock, &fail)) {
    return curCode == 1U ? 4U : 1U;
  }

  // Try 8-bit SDR (EXT_CSD[183]=2, SDC_CFG bw=2), then 4-bit SDR (EXT_CSD[183]=1, bw=1).
  const uint8_t candidates[2] = { 2, 1 };
  for (unsigned c = 0; c < 2; ++c) {
    uint8_t code = candidates[c];
    if (sendSwitch(base, 183, code, respOut)) {
      setControllerBusWidth(base, code);
      fail = 0;
      if (readBlocks(base, kUserdataLba, 1, testBlock, &fail) &&
          memcmp(refBlock, testBlock, kBlockSize) == 0) {
        return code == 2 ? 8U : 4U;
      }
      resetController(base);
    }
  }

  // Fallback to 1-bit SDR so boot is always preserved.
  (void)sendSwitch(base, 183, 0, nullptr);
  setControllerBusWidth(base, 0);
  return 1U;
}

static bool waitClockStable(uintptr_t base)
{
  for (unsigned i = 0; i < 100000U; ++i) {
    if ((read32(base, MSDC_CFG) & MSDC_CFG_CKSTB) != 0) {
      return true;
    }
    IODelay(1);
  }
  return false;
}

static bool setClockConfig(uintptr_t base, uint32_t ckmod, uint32_t ckdiv, bool hs400CkMode)
{
  uint32_t cfg = read32(base, MSDC_CFG);
  cfg &= ~MSDC_CFG_CKPDN;
  write32(base, MSDC_CFG, cfg);
  cfg &= ~(MSDC_CFG_CKMOD_MASK | MSDC_CFG_CKDIV_MASK | MSDC_CFG_HS400_CK_MODE);
  cfg |= ((ckmod & 3U) << MSDC_CFG_CKMOD_SHIFT) | ((ckdiv & 0xfffU) << MSDC_CFG_CKDIV_SHIFT);
  if (hs400CkMode) {
    cfg |= MSDC_CFG_HS400_CK_MODE;
  }
  write32(base, MSDC_CFG, cfg);
  bool stable = waitClockStable(base);
  write32(base, MSDC_CFG, cfg | MSDC_CFG_CKPDN);
  return stable;
}

static void setDataTimeout(uintptr_t base, uint32_t dtoc)
{
  uint32_t sc = read32(base, SDC_CFG);
  sc = (sc & ~SDC_CFG_DTOC_MASK) | ((dtoc & 0xffU) << SDC_CFG_DTOC_SHIFT);
  write32(base, SDC_CFG, sc);
}

// Single-block PIO read helper for CMD8 (SEND_EXT_CSD, 512B) and CMD21 (HS200 tuning, 128B).
static bool readSingleBlockCmd(uintptr_t base, uint32_t cmdIndex, uint32_t arg,
                               uint32_t blkSize, uint8_t *out)
{
  uint32_t status = 0;
  write32(base, MSDC_INTEN, 0);
  clearStatus(base, 0xffffffffU);
  write32(base, MSDC_FIFOCS, MSDC_FIFOCS_CLR);
  for (unsigned i = 0; i < 100000U && (read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_CLR); ++i) {
  }
  uint32_t pioCfg = read32(base, MSDC_CFG);
  if ((pioCfg & (MSDC_CFG_MODE | MSDC_CFG_PIO)) != (MSDC_CFG_MODE | MSDC_CFG_PIO)) {
    write32(base, MSDC_CFG, pioCfg | MSDC_CFG_MODE | MSDC_CFG_PIO);
  }
  if (!waitNotBusy(base, nullptr)) {
    return false;
  }
  write32(base, SDC_BLK_NUM, 1);
  write32(base, SDC_ARG, arg);
  write32(base, SDC_CMD,
          cmdIndex | (1U << SDC_CMD_RSP_TYPE_SHIFT) | SDC_CMD_SINGLE_BLK |
          (blkSize << SDC_CMD_BLK_SIZE_SHIFT));
  if (!waitCommand(base, &status)) {
    return false;
  }
  if (status & MSDC_INT_ERROR) {
    clearStatus(base, status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR));
    return false;
  }
  clearStatus(base, MSDC_INT_CMDRDY);
  if ((read32(base, SDC_RESP0) & kR1ErrorMask) != 0) {
    return false;
  }

  uint32_t got = 0;
  unsigned idle = 0;
  while (got < blkSize) {
    uint32_t avail = read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_RX_MASK;
    if (avail >= 4) {
      while (avail >= 4 && got + 4 <= blkSize) {
        uint32_t word = read32(base, MSDC_RXDATA);
        __builtin_memcpy(out + got, &word, 4);
        got += 4;
        avail -= 4;
      }
      idle = 0;
      continue;
    }
    status = read32(base, MSDC_INT);
    if (status & MSDC_INT_ERROR) {
      clearStatus(base, status & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR));
      return false;
    }
    if (++idle > 200000U) {
      return false;
    }
  }
  for (unsigned i = 0; i < 100000U; ++i) {
    status = read32(base, MSDC_INT);
    if (status & MSDC_INT_ERROR) {
      clearStatus(base, status & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR));
      return false;
    }
    if (status & MSDC_INT_XFER_COMPL) {
      clearStatus(base, MSDC_INT_XFER_COMPL);
      return true;
    }
  }
  return false;
}

// Standard JEDEC eMMC 5.1 (JESD84-B51) 8-bit HS200 CMD21 tuning block (128 bytes).
static const uint8_t kTuningBlock8Bit[128] = {
  0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00,
  0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc, 0xcc,
  0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff,
  0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee, 0xff,
  0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd,
  0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff, 0xbb,
  0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff, 0xff,
  0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee, 0xff,
  0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00,
  0x00, 0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc,
  0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff,
  0xff, 0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee,
  0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd,
  0xdd, 0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff,
  0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff,
  0xff, 0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee,
};

static bool findBestDelayWindow(uint32_t passMask, uint32_t *outDelay, uint32_t *outWidth)
{
  uint32_t bestStart = 0, bestLen = 0;
  uint32_t curStart = 0, curLen = 0;
  for (uint32_t d = 0; d < 32U; ++d) {
    if ((passMask & (1U << d)) != 0U) {
      if (curLen == 0U) {
        curStart = d;
      }
      curLen++;
      if (curLen > bestLen) {
        bestLen = curLen;
        bestStart = curStart;
      }
    } else {
      curLen = 0U;
    }
  }
  if (bestLen < 3U) {
    return false;
  }
  *outDelay = bestStart + (bestLen / 2U);
  if (outWidth) {
    *outWidth = bestLen;
  }
  return true;
}

struct EmmcSpeedResult {
  const char *modeName;
  uint32_t extCsdType;
  uint32_t tuneDelay;
  uint32_t tuneWidth;
  uint32_t dsTune;
  bool ddr;
};

static bool verify4kRead(uintptr_t base, const uint8_t *refBuf)
{
  static uint8_t testBuf[4096];
  uint32_t fail = 0;
  return readBlocks(base, kUserdataLba, 8, testBuf, &fail) &&
         memcmp(refBuf, testBuf, sizeof(testBuf)) == 0;
}

// Progressive bit-verified eMMC speed upgrade:
//   HS400 (200 MHz 8-bit DDR, 400 MB/s) -> HS200 (200 MHz 8-bit SDR, 200 MB/s)
//   -> DDR52 (50 MHz 8-bit DDR, 100 MB/s) -> DDR52 (25 MHz) -> SDR50 fallback.
static EmmcSpeedResult upgradeEmmcSpeed(uintptr_t base, uintptr_t top)
{
  EmmcSpeedResult res = { "SDR50", 0, 0, 0, 0, false };
  static uint8_t refBuf[4096];
  uint32_t fail = 0;
  if (!readBlocks(base, kUserdataLba, 8, refBuf, &fail)) {
    return res;
  }

  uint32_t origCfg = read32(base, MSDC_CFG);
  uint32_t origCkdiv = (origCfg & MSDC_CFG_CKDIV_MASK) >> MSDC_CFG_CKDIV_SHIFT;
  uint32_t origTopCtrl = read32(top, EMMC_TOP_CONTROL);
  uint32_t origTopCmd = read32(top, EMMC_TOP_CMD);
  uint32_t origDsTune = read32(top, EMMC50_PAD_DS_TUNE);
  uint32_t origEmmc50Cfg0 = read32(base, EMMC50_CFG0);
  uint32_t origEmmc50Cfg3 = read32(base, EMMC50_CFG3);
  uint32_t origPb2 = read32(base, MSDC_PATCH_BIT2);

  // Optional boot-arg: emmc-mode=0(auto HS400->HS200->DDR52), 1(DDR52), 2(HS200), 3(HS400).
  uint32_t modePref = 0;
  (void)PE_parse_boot_argn("emmc-mode", &modePref, sizeof(modePref));

  static uint8_t extCsd[512];
  if (readSingleBlockCmd(base, 8U, 0U, 512U, extCsd)) {
    res.extCsdType = extCsd[196];
  } else {
    resetController(base);
  }

  bool tryHs200 = (modePref != 1U) && ((res.extCsdType & 0x10U) != 0U);
  bool tryHs400 = (modePref == 0U || modePref == 3U) && ((res.extCsdType & 0x40U) != 0U);

  // Stage A: HS200 (8-bit SDR @ 200 MHz, ckmod=0, ckdiv=0 => F_src/2 = 200 MHz)
  if (tryHs200) {
    setDataTimeout(base, 0x50U);
    if (sendSwitch(base, 185, 2, nullptr) && setClockConfig(base, 0U, 0U, false)) {
      uint32_t passMask = 0U;
      static uint8_t tuneBuf[128];
      for (uint32_t d = 0; d < 32U; ++d) {
        uint32_t tc = (origTopCtrl & ~TOP_PAD_DAT_RD_RXDLY_MASK) |
                      TOP_DELAY_EN | TOP_PAD_DAT_RD_RXDLY_SEL |
                      (d << TOP_PAD_DAT_RD_RXDLY_SHIFT);
        uint32_t tcmd = (origTopCmd & ~TOP_PAD_CMD_RXDLY_MASK) |
                        TOP_PAD_CMD_RD_RXDLY_SEL |
                        (d << TOP_PAD_CMD_RXDLY_SHIFT);
        write32(top, EMMC_TOP_CONTROL, tc);
        write32(top, EMMC_TOP_CMD, tcmd);
        if (readSingleBlockCmd(base, 21U, 0U, 128U, tuneBuf) &&
            memcmp(tuneBuf, kTuningBlock8Bit, 128U) == 0) {
          passMask |= (1U << d);
        } else {
          resetController(base);
        }
      }

      uint32_t bestDelay = 0, bestWidth = 0;
      if (findBestDelayWindow(passMask, &bestDelay, &bestWidth)) {
        uint32_t tunedTopCtrl = (origTopCtrl & ~TOP_PAD_DAT_RD_RXDLY_MASK) |
                                TOP_DELAY_EN | TOP_PAD_DAT_RD_RXDLY_SEL |
                                (bestDelay << TOP_PAD_DAT_RD_RXDLY_SHIFT);
        uint32_t tunedTopCmd = (origTopCmd & ~TOP_PAD_CMD_RXDLY_MASK) |
                               TOP_PAD_CMD_RD_RXDLY_SEL |
                               (bestDelay << TOP_PAD_CMD_RXDLY_SHIFT);
        write32(top, EMMC_TOP_CONTROL, tunedTopCtrl);
        write32(top, EMMC_TOP_CMD, tunedTopCmd);
        resetController(base);

        if (verify4kRead(base, refBuf)) {
          res.modeName = "HS200";
          res.tuneDelay = bestDelay;
          res.tuneWidth = bestWidth;
          res.ddr = false;

          // Stage B: HS400 (JEDEC §6.6.2.3: HS200 -> HS@50MHz -> 8-bit DDR -> HS400@200MHz DDR)
          if (tryHs400) {
            bool hs400Ok = false;
            if (sendSwitch(base, 185, 1, nullptr) &&
                setClockConfig(base, 0U, origCkdiv ? origCkdiv : 2U, false)) {
              write32(top, EMMC_TOP_CONTROL, origTopCtrl);
              write32(top, EMMC_TOP_CMD, origTopCmd);
              if (sendSwitch(base, 183, 6, nullptr) &&
                  sendSwitch(base, 185, 3, nullptr)) {
                // MT6768 HS400 requires CFGCRCSTS=0 in PATCH_BIT2 and OUTS_WR=2 in EMMC50_CFG3.
                write32(base, MSDC_PATCH_BIT2, origPb2 & ~MSDC_PATCH_BIT2_CFGCRCSTS);
                write32(base, EMMC50_CFG3, (origEmmc50Cfg3 & ~EMMC50_CFG3_OUTS_WR_MASK) | 2U);
                write32(base, EMMC50_CFG0, origEmmc50Cfg0 |
                        EMMC50_CFG_PADCMD_LATCHCK | EMMC50_CFG_CMD_RESP_SEL | EMMC50_CFG_CFCSTS_SEL);
                write32(top, EMMC_TOP_CONTROL, origTopCtrl | TOP_SDC_RX_ENH_EN);
                write32(top, EMMC_TOP_CMD, tunedTopCmd);
                write32(top, EMMC50_PAD_DS_TUNE, kMerlinxHs400DsDelay);
                if (setClockConfig(base, 3U, 0U, true)) {
                  resetController(base);
                  setDataTimeout(base, 0x08U);
                  if (verify4kRead(base, refBuf)) {
                    res.dsTune = kMerlinxHs400DsDelay;
                    hs400Ok = true;
                  } else {
                    // Fast DS_DLY1 sweep using single-block CMD8 (512B) with early bailout (<100ms).
                    uint32_t dsMask = 0U;
                    static uint8_t dsProbeBuf[512];
                    for (uint32_t d1 = 0; d1 < 32U; ++d1) {
                      uint32_t dsVal = PAD_DS_DLY_SEL | (d1 << PAD_DS_DLY1_SHIFT) | (kMerlinxHs400DsDelay & PAD_DS_DLY3_MASK);
                      write32(top, EMMC50_PAD_DS_TUNE, dsVal);
                      resetController(base);
                      if (readSingleBlockCmd(base, 8U, 0U, 512U, dsProbeBuf) &&
                          dsProbeBuf[196] == res.extCsdType) {
                        dsMask |= (1U << d1);
                      }
                      if (d1 == 15U && dsMask == 0U) {
                        break;
                      }
                    }
                    uint32_t bestD1 = 0, bestD1W = 0;
                    if (findBestDelayWindow(dsMask, &bestD1, &bestD1W)) {
                      uint32_t dsVal = PAD_DS_DLY_SEL | (bestD1 << PAD_DS_DLY1_SHIFT) | (kMerlinxHs400DsDelay & PAD_DS_DLY3_MASK);
                      write32(top, EMMC50_PAD_DS_TUNE, dsVal);
                      resetController(base);
                      if (verify4kRead(base, refBuf)) {
                        res.dsTune = dsVal;
                        hs400Ok = true;
                      }
                    }
                  }
                  setDataTimeout(base, 0x50U);
                }
              }
            }
            if (hs400Ok) {
              res.modeName = "HS400";
              res.ddr = true;
              return res;
            }
            // HS400 failed -> restore verified HS200 cleanly
            write32(base, MSDC_PATCH_BIT2, origPb2);
            write32(base, EMMC50_CFG3, origEmmc50Cfg3);
            write32(base, EMMC50_CFG0, origEmmc50Cfg0);
            write32(top, EMMC50_PAD_DS_TUNE, origDsTune);
            (void)setClockConfig(base, 0U, origCkdiv ? origCkdiv : 2U, false);
            write32(top, EMMC_TOP_CONTROL, origTopCtrl);
            write32(top, EMMC_TOP_CMD, origTopCmd);
            resetController(base);
            (void)sendSwitch(base, 185, 1, nullptr);
            (void)sendSwitch(base, 183, 2, nullptr);
            setControllerBusWidth(base, 2U);
            if (sendSwitch(base, 185, 2, nullptr) && setClockConfig(base, 0U, 0U, false)) {
              write32(top, EMMC_TOP_CONTROL, tunedTopCtrl);
              write32(top, EMMC_TOP_CMD, tunedTopCmd);
              resetController(base);
              if (verify4kRead(base, refBuf)) {
                return res;
              }
            }
          } else {
            return res;
          }
        }
      }
    }
    // HS200 failed -> cleanly drop back to 8-bit HS@50MHz before trying DDR52
    write32(base, MSDC_PATCH_BIT2, origPb2);
    write32(base, EMMC50_CFG3, origEmmc50Cfg3);
    write32(base, EMMC50_CFG0, origEmmc50Cfg0);
    write32(top, EMMC50_PAD_DS_TUNE, origDsTune);
    write32(top, EMMC_TOP_CONTROL, origTopCtrl);
    write32(top, EMMC_TOP_CMD, origTopCmd);
    (void)setClockConfig(base, 0U, origCkdiv ? origCkdiv : 2U, false);
    resetController(base);
    (void)sendSwitch(base, 185, 1, nullptr);
    (void)sendSwitch(base, 183, 2, nullptr);
    setControllerBusWidth(base, 2U);
  }

  // Stage C: DDR52 (try true 50 MHz DDR ckdiv=1 first, then fallback ckdiv=origCkdiv)
  if (sendSwitch(base, 183, 6, nullptr)) {
    const uint32_t ddrDivs[2] = { 1U, origCkdiv ? origCkdiv : 2U };
    for (unsigned i = 0; i < 2U; ++i) {
      if (setClockConfig(base, 2U, ddrDivs[i], false)) {
        resetController(base);
        if (verify4kRead(base, refBuf)) {
          res.modeName = (ddrDivs[i] == 1U) ? "DDR52-50M" : "DDR52-25M";
          res.ddr = true;
          return res;
        }
      }
    }
    resetController(base);
  }

  // Final safe fallback: 8-bit SDR50
  (void)setClockConfig(base, 0U, origCkdiv ? origCkdiv : 2U, false);
  (void)sendSwitch(base, 183, 2, nullptr);
  setControllerBusWidth(base, 2U);
  resetController(base);
  return res;
}

// MSDC0 GIC SPI 100 (INTID 132) interrupt-driven DMA completion state.
static IOLock *gIrqLock = nullptr;
static uint32_t gIrqEvent = 0;
static volatile uint32_t gIrqReady = 0;
static volatile uint32_t gIrqCount = 0;
static volatile uint32_t gIrqSeq = 0;
static volatile uint32_t gIrqWakeups = 0;
static uintptr_t gIrqBase = 0;

static void msdcIrqHandler(void * /*context*/)
{
  uintptr_t base = gIrqBase;
  if (!base) {
    return;
  }
  uint32_t st = read32(base, MSDC_INT);
  if (st == 0U) {
    return;
  }
  // Mask MSDC_INTEN immediately so the level-triggered line de-asserts cleanly
  // while preserving MSDC_INT status bits for readBlocksDma().
  write32(base, MSDC_INTEN, 0U);
  __asm__ volatile("dsb sy" ::: "memory");
  __atomic_add_fetch(&gIrqCount, 1U, __ATOMIC_RELAXED);
  __atomic_add_fetch(&gIrqSeq, 1U, __ATOMIC_RELEASE);
  if (gIrqLock) {
    IOLockWakeup(gIrqLock, &gIrqEvent, /*oneThread=*/false);
  }
}

// Read blocks via MT6768 MSDC0 Basic DMA into a <4 GiB physically contiguous buffer.
static bool readBlocksDma(uintptr_t base, uint64_t lba, uint32_t blocks,
                          uint8_t *dmaVirt, uint64_t dmaPhys, uint32_t *failure)
{
  uint32_t status = 0;
  uint32_t total = blocks * kBlockSize;

  if (!blocks || !dmaVirt || !dmaPhys || lba > 0xffffffffULL ||
      dmaPhys + total > 0x100000000ULL) {
    *failure = 1;
    return false;
  }

  uint32_t dmaCfg = read32(base, MSDC_CFG);
  if ((dmaCfg & (MSDC_CFG_MODE | MSDC_CFG_PIO)) != MSDC_CFG_MODE) {
    write32(base, MSDC_CFG, (dmaCfg | MSDC_CFG_MODE) & ~MSDC_CFG_PIO);
  }
  write32(base, MSDC_DMA_CFG, 0);
  write32(base, MSDC_INTEN, 0);
  clearStatus(base, 0xffffffffU);
  write32(base, MSDC_FIFOCS, MSDC_FIFOCS_CLR);
  for (unsigned clrSpin = 0; clrSpin < 100000U && (read32(base, MSDC_FIFOCS) & MSDC_FIFOCS_CLR); ++clrSpin) {
  }

  if (!waitNotBusy(base, failure)) {
    return false;
  }

  // Clean & invalidate CPU cache lines before device writes to DRAM.
  flush_dcache64(dmaPhys, total, 1);
  __asm__ volatile("dsb sy" ::: "memory");

  write32(base, MSDC_DMA_SA, static_cast<uint32_t>(dmaPhys));
  write32(base, MSDC_DMA_LEN, total);
  write32(base, SDC_BLK_NUM, blocks);
  write32(base, SDC_ARG, static_cast<uint32_t>(lba));

  uint32_t command = blocks == 1 ? 17U : 18U;
  uint32_t transfer = blocks == 1 ? SDC_CMD_SINGLE_BLK : SDC_CMD_MULTIPLE_BLK;
  write32(base, SDC_CMD,
          command | (1U << SDC_CMD_RSP_TYPE_SHIFT) | transfer |
          (kBlockSize << SDC_CMD_BLK_SIZE_SHIFT));

  if (!waitCommand(base, &status)) {
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 2;
    return false;
  }
  if (status & MSDC_INT_ERROR) {
    clearStatus(base, status & (MSDC_INT_CMDRDY | MSDC_INT_ERROR));
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 3;
    return false;
  }
  clearStatus(base, MSDC_INT_CMDRDY);

  if ((read32(base, SDC_RESP0) & kR1ErrorMask) != 0) {
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 7;
    return false;
  }

  // Start Basic DMA (64-byte burst, LASTBUF=1).
  write32(base, MSDC_DMA_CTRL,
          MSDC_DMA_CTRL_BRUSTSZ_64B | MSDC_DMA_CTRL_LASTBUF | MSDC_DMA_CTRL_START);

  bool completed = false;
  const bool useIrq = (__atomic_load_n(&gIrqReady, __ATOMIC_ACQUIRE) != 0U) &&
                      (gIrqLock != nullptr) && (blocks >= 32U);
  const uint32_t kFastSpins = 40U;
  for (unsigned i = 0; i < kMaxPolls; ++i) {
    status = read32(base, MSDC_INT);
    if (status & MSDC_INT_ERROR) {
      write32(base, MSDC_INTEN, 0U);
      clearStatus(base, status & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR));
      write32(base, MSDC_DMA_CTRL, MSDC_DMA_CTRL_STOP);
      for (unsigned s = 0; s < 100000U && (read32(base, MSDC_DMA_CFG) & MSDC_DMA_CFG_STS); ++s) {
        IODelay(1);
      }
      if (blocks > 1) {
        (void)stopTransfer(base);
      }
      *failure = 4;
      return false;
    }
    if ((status & MSDC_INT_XFER_COMPL) &&
        (read32(base, MSDC_DMA_CFG) & MSDC_DMA_CFG_STS) == 0) {
      write32(base, MSDC_INTEN, 0U);
      clearStatus(base, MSDC_INT_XFER_COMPL);
      completed = true;
      break;
    }
    if (useIrq && i >= kFastSpins && (status & MSDC_INT_XFER_COMPL) == 0U) {
      IOLockLock(gIrqLock);
      uint32_t seqBefore = __atomic_load_n(&gIrqSeq, __ATOMIC_ACQUIRE);
      write32(base, MSDC_INTEN, MSDC_INT_XFER_COMPL | MSDC_INT_ERROR);
      __asm__ volatile("dsb sy" ::: "memory");
      if ((read32(base, MSDC_INT) & (MSDC_INT_XFER_COMPL | MSDC_INT_ERROR)) == 0U) {
        uint64_t deltaAbs = 0;
        nanoseconds_to_absolutetime(UINT64_C(2000000), &deltaAbs);
        int waitRes = IOLockSleepDeadline(gIrqLock, &gIrqEvent,
                                          mach_absolute_time() + deltaAbs, THREAD_UNINT);
        if (waitRes == THREAD_AWAKENED ||
            __atomic_load_n(&gIrqSeq, __ATOMIC_ACQUIRE) != seqBefore) {
          uint32_t w = __atomic_add_fetch(&gIrqWakeups, 1U, __ATOMIC_RELAXED);
          if (w == 1U || (w % 50000U) == 0U) {
            if (native_musb_log_printf) {
              native_musb_log_printf("[EMMC-IRQ] wakeup active intid=%u count=%u wakeups=%u\n",
                                     kMsdc0SpiIntid,
                                     __atomic_load_n(&gIrqCount, __ATOMIC_RELAXED), w);
            }
          }
        }
      }
      write32(base, MSDC_INTEN, 0U);
      IOLockUnlock(gIrqLock);
      continue;
    }
    pollPause(i);
  }
  write32(base, MSDC_INTEN, 0U);
  if (!completed) {
    write32(base, MSDC_DMA_CTRL, MSDC_DMA_CTRL_STOP);
    for (unsigned s = 0; s < 100000U && (read32(base, MSDC_DMA_CFG) & MSDC_DMA_CFG_STS); ++s) {
      IODelay(1);
    }
    if (blocks > 1) {
      (void)stopTransfer(base);
    }
    *failure = 5;
    return false;
  }

  if (blocks > 1 && !stopTransfer(base)) {
    *failure = 6;
    return false;
  }

  // Invalidate CPU cache so reads observe the DMA-written DRAM contents.
  __asm__ volatile("dsb sy" ::: "memory");
  flush_dcache64(dmaPhys, total, 1);
  __asm__ volatile("dsb sy" ::: "memory");

  *failure = 0;
  return true;
}

static uint32_t le32(const uint8_t *at)
{
  return uint32_t(at[0]) | (uint32_t(at[1]) << 8) | (uint32_t(at[2]) << 16) | (uint32_t(at[3]) << 24);
}

static uint64_t le64(const uint8_t *at)
{
  return uint64_t(le32(at)) | (uint64_t(le32(at + 4)) << 32);
}

struct EmmcWindow {
  char name[32];
  uint64_t offset;
  uint64_t size;
  uint8_t sha256[32];
};

struct EmmcLayout {
  uint64_t imageBytes;
  uint32_t windows;
  EmmcWindow window[4];
  uint32_t manifestStatus;
  uint32_t magic0, magic1;
};

// Parse the SHNGROOT manifest at the start of the userdata partition. The
// manifest uses 4096-byte blocks and describes byte offsets inside the image.
static bool findEmmcLayout(uintptr_t base, EmmcLayout *layout)
{
  uint8_t *block = static_cast<uint8_t *>(IOMalloc(4096));
  if (!block) {
    return false;
  }
  bzero(layout, sizeof(*layout));
  uint32_t failure = 0;
  if (!readBlocks(base, kUserdataLba, 8, block, &failure)) {
    layout->manifestStatus = 8;
    layout->magic0 = failure;
    IOFree(block, 4096);
    return true;
  }
  layout->magic0 = le32(block);
  layout->magic1 = le32(block + 4);
  layout->manifestStatus = 1;
  if (layout->magic0 == 0x474e4853U && layout->magic1 == 0x544f4f52U) {
    uint32_t version = le32(block + 8);
    uint32_t count = le32(block + 12);
    uint64_t imageBytes = le64(block + 16);
    layout->manifestStatus = 2;
    if (version == 1 && count && count <= 4) {
      SHA256_CTX context;
      uint8_t digest[32];
      SHA256_Init(&context);
      SHA256_Update(&context, block, 4064);
      SHA256_Final(digest, &context);
      layout->manifestStatus = 3;
      if (memcmp(digest, block + 4064, 32) == 0) {
        layout->manifestStatus = 4;
        bool bounds = imageBytes >= 4096 && !(imageBytes & 4095) &&
                      imageBytes <= kUserdataBytes;
        for (uint32_t index = 0; index < count && bounds; index++) {
          const uint8_t *entry = block + 24 + 128 * index;
          uint64_t offset = le64(entry + 32), size = le64(entry + 40);
          if ((offset & 4095) || offset < 4096 || (size & 511) || !size ||
              offset >= imageBytes || size > imageBytes - offset ||
              ((size + 4095) & ~4095ULL) > imageBytes - offset) {
            bounds = false;
            break;
          }
          if (le32(entry + 48) != 512 || le32(entry + 52) != 1) {
            layout->manifestStatus = 7;
            bounds = false;
            break;
          }
          unsigned length = 0;
          while (length < 32 && entry[length] >= 0x20 && entry[length] <= 0x7e) {
            ++length;
          }
          if (!length || length == 32 || entry[length] != 0) {
            layout->manifestStatus = 5;
            bounds = false;
            break;
          }
          for (uint32_t prior = 0; prior < index; ++prior) {
            const EmmcWindow &other = layout->window[prior];
            if (!strcmp(reinterpret_cast<const char *>(entry), other.name)) {
              layout->manifestStatus = 5;
              bounds = false;
              break;
            }
            if (offset < other.offset + ((other.size + 4095) & ~4095ULL) &&
                other.offset < offset + ((size + 4095) & ~4095ULL)) {
              layout->manifestStatus = 6;
              bounds = false;
              break;
            }
          }
          if (!bounds) {
            break;
          }
          memcpy(layout->window[index].name, entry, 32);
          layout->window[index].name[31] = 0;
          layout->window[index].offset = offset;
          layout->window[index].size = size;
          memcpy(layout->window[index].sha256, entry + 56, 32);
        }
        if (bounds) {
          layout->windows = count;
          layout->imageBytes = imageBytes;
          layout->manifestStatus = 0;
        }
      }
    }
  }
  IOFree(block, 4096);
  return true;
}

static IOLock *gControllerLock = nullptr;
static uintptr_t gControllerBase = 0;
static uint64_t gWindowLba[4];
static uint64_t gWindowBytes[4];
static unsigned gWindowCount;
static IOBufferMemoryDescriptor *gDmaDesc = nullptr;
static uint8_t *gDmaVirt = nullptr;
static uint64_t gDmaPhys = 0;
static uint32_t gDmaBlocks = 0;

} // namespace

class NativeEmmcBlock : public IOBlockStorageDevice {
  OSDeclareDefaultStructors(NativeEmmcBlock)
  uint64_t absoluteLba = 0;
  uint64_t bytes = 0;
  char label[32] = {};
  uint8_t *bounce = nullptr;
  IOLock *windowLock = nullptr;
  bool online = false;
public:
  const char *windowLabel() const { return label; }
  bool isRootWindow() const { return !strcmp(label, "OS"); }
  bool isTrustedWindow() const { return isRootWindow() || !strcmp(label, "SystemOS"); }
  bool isOnline() const { return online; }
  bool configure(const char *name, uint64_t lba, uint64_t size);
  bool start(IOService *provider) override;
  void free() override;
  IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
  IOReturn doFormatMedia(UInt64) override { return kIOReturnNotWritable; }
  UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
  char *getVendorString() override { return const_cast<char *>("Native"); }
  char *getProductString() override { return label; }
  char *getRevisionString() override { return const_cast<char *>("1.0"); }
  char *getAdditionalDeviceInfoString() override { return const_cast<char *>("eMMC userdata window, read-only"); }
  IOReturn reportBlockSize(UInt64 *value) override { *value = 512; return kIOReturnSuccess; }
  IOReturn reportEjectability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportMaxValidBlock(UInt64 *value) override { *value = bytes / 512 - 1; return kIOReturnSuccess; }
  IOReturn reportMediaState(bool *present, bool *changed) override {
    *present = online;
    if (changed) {
      *changed = false;
    }
    return kIOReturnSuccess;
  }
  IOReturn reportRemovability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportWriteProtection(bool *value) override { *value = true; return kIOReturnSuccess; }
  IOReturn doSynchronizeCache() override { return online ? kIOReturnSuccess : kIOReturnNotReady; }
  IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
  IOReturn getWriteCacheState(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
  IOReturn doAsyncReadWrite(IOMemoryDescriptor *, UInt64, UInt64, IOStorageAttributes *, IOStorageCompletion *) override;
};

OSDefineMetaClassAndStructors(NativeEmmcBlock, IOBlockStorageDevice)

static char native_emmc_uuid_fold(char value)
{
  return value >= 'a' && value <= 'z' ? value - ('a' - 'A') : value;
}

static bool native_emmc_uuid_equals(const char *left, const char *right)
{
  if (!left || !right) {
    return false;
  }
  while (*left && *right) {
    if (native_emmc_uuid_fold(*left++) != native_emmc_uuid_fold(*right++)) {
      return false;
    }
  }
  return !*left && !*right;
}

static const char *native_emmc_window_for_uuid(const char *uuid)
{
  if (native_emmc_uuid_equals(uuid, CONFIG_XNU_DW_NATIVEEMMC_OS_UUID)) {
    return "OS";
  }
#ifdef CONFIG_XNU_DW_NATIVEEMMC_EXTRA_OS_UUID
  if (CONFIG_XNU_DW_NATIVEEMMC_EXTRA_OS_UUID[0] &&
      native_emmc_uuid_equals(uuid, CONFIG_XNU_DW_NATIVEEMMC_EXTRA_OS_UUID)) {
    return "OS";
  }
#endif
  if (native_emmc_uuid_equals(uuid, CONFIG_XNU_DW_NATIVEEMMC_SYSTEMOS_UUID)) {
    return "SystemOS";
  }
#ifdef CONFIG_XNU_DW_NATIVEEMMC_EXTRA_SYSTEMOS_UUID
  if (CONFIG_XNU_DW_NATIVEEMMC_EXTRA_SYSTEMOS_UUID[0] &&
      native_emmc_uuid_equals(uuid, CONFIG_XNU_DW_NATIVEEMMC_EXTRA_SYSTEMOS_UUID)) {
    return "SystemOS";
  }
#endif
  return nullptr;
}

extern "C" int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size)
{
  if (!uuid || !device || !path || size < 6 || strlen(uuid) != 36) {
    return 0;
  }
  const char *expected = native_emmc_window_for_uuid(uuid);
  if (!expected) {
    return 0;
  }
  *device = NODEV;
  path[0] = 0;
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(1);
  OSString *wanted = OSString::withCString(uuid);
  if (!matching || !properties || !wanted) {
    OSSafeReleaseNULL(wanted);
    OSSafeReleaseNULL(properties);
    OSSafeReleaseNULL(matching);
    return 0;
  }
  bool prepared = properties->setObject("UUID", wanted) &&
                  matching->setObject("IOPropertyMatch", properties);
  wanted->release();
  properties->release();
  if (!prepared) {
    matching->release();
    return 0;
  }
  OSIterator *iterator = IOService::getMatchingServices(matching);
  matching->release();
  if (!iterator) {
    return 0;
  }
  bool authenticated = false;
  unsigned matches = 0;
  dev_t candidate = NODEV;
  char candidatePath[64] = {};
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) {
      continue;
    }
    if (++matches != 1) {
      authenticated = false;
      break;
    }
    OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
    OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
    OSNumber *majorNumber = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
    OSNumber *minorNumber = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
    if (!identity || !native_emmc_uuid_equals(identity->getCStringNoCopy(), uuid) || !name || !majorNumber ||
        !minorNumber || !name->getLength() || name->getLength() >= sizeof(candidatePath) - 6 ||
        name->getLength() >= size - 6 || majorNumber->unsigned64BitValue() > 255 ||
        minorNumber->unsigned64BitValue() > 0xffffff) {
      continue;
    }
    for (IOService *provider = media; provider; provider = provider->getProvider()) {
      NativeEmmcBlock *block = OSDynamicCast(NativeEmmcBlock, provider);
      if (!block) {
        continue;
      }
      authenticated = block->isOnline() && !strcmp(block->windowLabel(), expected);
      if (authenticated) {
        candidate = static_cast<dev_t>(makedev(majorNumber->unsigned32BitValue(),
                                               minorNumber->unsigned32BitValue()));
        snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
      }
      break;
    }
  }
  iterator->release();
  if (!authenticated || matches != 1) {
    return 0;
  }
  *device = candidate;
  strlcpy(path, candidatePath, size);
  return 1;
}

// The offline OS image cannot satisfy Apple's per-device root seal. Accept the root only
// when it was mounted from one of the read-only target windows this driver published.
extern "C" int native_verified_block_root_authorized(dev_t device)
{
  unsigned root = 0;
  PE_parse_boot_argn("native-emmc-root", &root, sizeof(root));
  if (!root) {
    return 0;
  }
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(2);
  OSNumber *majorNumber = OSNumber::withNumber(static_cast<unsigned>(major(device)), 32);
  OSNumber *minorNumber = OSNumber::withNumber(static_cast<unsigned>(minor(device)), 32);
  if (!matching || !properties || !majorNumber || !minorNumber) {
    OSSafeReleaseNULL(minorNumber);
    OSSafeReleaseNULL(majorNumber);
    OSSafeReleaseNULL(properties);
    OSSafeReleaseNULL(matching);
    return 0;
  }
  bool prepared = properties->setObject(kIOBSDMajorKey, majorNumber) &&
                  properties->setObject(kIOBSDMinorKey, minorNumber) &&
                  matching->setObject("IOPropertyMatch", properties);
  minorNumber->release();
  majorNumber->release();
  properties->release();
  if (!prepared) {
    matching->release();
    return 0;
  }
  OSIterator *iterator = IOService::getMatchingServices(matching);
  matching->release();
  if (!iterator) {
    return 0;
  }
  bool authorized = false;
  unsigned matches = 0;
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media || ++matches != 1) {
      authorized = false;
      break;
    }
    OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
    const char *expectedWindow = identity ? native_emmc_window_for_uuid(identity->getCStringNoCopy()) : nullptr;
    for (IOService *provider = media; provider; provider = provider->getProvider()) {
      NativeEmmcBlock *block = OSDynamicCast(NativeEmmcBlock, provider);
      if (block) {
        authorized = block->isTrustedWindow() && block->isOnline() &&
                     (!expectedWindow || !strcmp(block->windowLabel(), expectedWindow));
        break;
      }
    }
  }
  iterator->release();
  return authorized && matches == 1;
}

bool NativeEmmcBlock::configure(const char *name, uint64_t lba, uint64_t size)
{
  if (!name || !size || (size & 511) || !(lba + size / 512 <= 0x100000000ULL)) {
    return false;
  }
  strlcpy(label, name, sizeof(label));
  absoluteLba = lba;
  bytes = size;
  windowLock = IOLockAlloc();
  if (!windowLock) {
    return false;
  }
  bounce = static_cast<uint8_t *>(IOMalloc(kTransferBytes));
  return bounce != nullptr;
}

bool NativeEmmcBlock::start(IOService *provider)
{
  if (!bounce || !windowLock || !IOBlockStorageDevice::start(provider)) {
    return false;
  }
  online = true;
  registerService();
  __atomic_fetch_add(&native_emmc_blocks_published, 1, __ATOMIC_RELAXED);
  return true;
}

IOReturn NativeEmmcBlock::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                                           IOStorageAttributes *attributes, IOStorageCompletion *completion)
{
  if (!buffer || !completion || !completion->action || !count || block >= bytes / 512 ||
      count > bytes / 512 - block || buffer->getLength() < count * 512) {
    return kIOReturnBadArgument;
  }
  if (buffer->getDirection() != kIODirectionIn) {
    return kIOReturnNotWritable;
  }
  if (!online) {
    return kIOReturnNotReady;
  }

  /* Classify I/O priority from XNU IOStorageAttributes::tier (0=UI/IN, >=2=UT/BG)
   * with fallback to current thread QoS tier when attributes are absent. */
  bool isHighPrio = true;
  if (attributes != nullptr && attributes->priority >= kIOStoragePriorityLow) {
    isHighPrio = false;
  } else if (attributes == nullptr && merlinx_dvfs_current_qos_tier != nullptr) {
    isHighPrio = (merlinx_dvfs_current_qos_tier() >= 2);
  }
  if (isHighPrio) {
    __atomic_fetch_add(&gEmmcHighPrioInFlight, 1U, __ATOMIC_ACQ_REL);
  } else if (__atomic_load_n(&gEmmcHighPrioInFlight, __ATOMIC_ACQUIRE) > 0U) {
    /* Brief sub-ms yield so foreground reads cut ahead without timer-coalesced stall */
    IODelay(200);
  }

  IOReturn result = kIOReturnSuccess;
  uint64_t done = 0;
  IOLockLock(windowLock);
  while (done < count) {
    const bool useDma = gUseDma && gDmaVirt && gDmaPhys && gDmaBlocks > 0;
    uint32_t maxChunk = (useDma && gDmaBlocks <= kTransferBlocks) ? gDmaBlocks : kTransferBlocks;
    uint32_t n = static_cast<uint32_t>(count - done);
    if (n > maxChunk) {
      n = maxChunk;
    }
    uint32_t failure = 0;
    bool ok = false;
    const uint64_t t0 = emmcNowUs();
    IOLockLock(gControllerLock);
    emmcEnsureClockOn(gControllerBase);
    const uint32_t spinBudget = (emmcPmEnabled() && !isHighPrio)
        ? static_cast<uint32_t>(CONFIG_XNU_DW_EMMC_PM_UI_SPIN_POLLS)
        : static_cast<uint32_t>(kSpinPolls);
    __atomic_store_n(&gEmmcActiveSpinBudget, spinBudget, __ATOMIC_RELAXED);
    bool attemptDma = useDma;
    for (unsigned attempt = 0; attempt < 4; ++attempt) {
      failure = 0;
      if (attemptDma && attempt >= 2) {
        attemptDma = false;
        gUseDma = false;
      }
      ok = attemptDma
               ? readBlocksDma(gControllerBase, absoluteLba + block + done, n, gDmaVirt, gDmaPhys, &failure)
               : readBlocks(gControllerBase, absoluteLba + block + done, n, bounce, &failure);
      if (ok) {
        break;
      }
      if (native_gop_text) {
        char errLine[64];
        snprintf(errLine, sizeof(errLine), "EMMC RD ERR f%u lba%llx n%u try%u",
                 failure, (unsigned long long)(absoluteLba + block + done), n, attempt + 1);
        native_gop_text(13, errLine);
      }
      (void)stopTransfer(gControllerBase);
      resetController(gControllerBase);
      IODelay(1000 * (attempt + 1));
    }
    const IOByteCount chunkBytes = static_cast<IOByteCount>(n) * kBlockSize;
    bool copyOk = false;
    if (ok) {
      const void *srcBuf = attemptDma ? static_cast<const void *>(gDmaVirt) : static_cast<const void *>(bounce);
      copyOk = (buffer->writeBytes(done * kBlockSize, srcBuf, chunkBytes) == chunkBytes);
    }
    __atomic_store_n(&gEmmcLastIoUs, emmcNowUs(), __ATOMIC_RELAXED);
    IOLockUnlock(gControllerLock);
    __atomic_fetch_add(&native_emmc_read_us_total, emmcNowUs() - t0, __ATOMIC_RELAXED);
    if (!ok || !copyOk) {
      result = kIOReturnIOError;
      break;
    }
    done += n;
    __atomic_fetch_add(&native_emmc_block_reads, 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&native_emmc_blocks_read_total, n, __ATOMIC_RELAXED);
  }
  IOLockUnlock(windowLock);
  if (isHighPrio) {
    __atomic_fetch_sub(&gEmmcHighPrioInFlight, 1U, __ATOMIC_RELEASE);
  }
  if (result != kIOReturnSuccess) {
    __atomic_fetch_add(&native_emmc_block_failures, 1, __ATOMIC_RELAXED);
  }

  completion->action(completion->target, completion->parameter, result, done * 512);
  return kIOReturnSuccess;
}

void NativeEmmcBlock::free()
{
  if (bounce) {
    IOFree(bounce, kTransferBytes);
    bounce = nullptr;
  }
  if (windowLock) {
    IOLockFree(windowLock);
    windowLock = nullptr;
  }
  IOBlockStorageDevice::free();
}

class NativeEmmc : public IOService {
  OSDeclareDefaultStructors(NativeEmmc)
  OSSharedPtr<IOMemoryMap> fBaseMap;
  OSSharedPtr<IOMemoryMap> fTopMap;
  OSSharedPtr<IOMemoryMap> fIntpolMap;
  uintptr_t fBase = 0;
  uintptr_t fTop = 0;
  bool startRoot(IOService *provider);
public:
  IOService *probe(IOService *provider, SInt32 *score) override;
  bool start(IOService *provider) override;
  void stop(IOService *provider) override;
};

OSDefineMetaClassAndStructors(NativeEmmc, IOService)

static NativeEmmcBlock *gPendingDevice[4];
static unsigned gPublicationOrder[4];
static unsigned gPublicationCount;
static NativeEmmc *gPendingProvider;

static void reportMedia(unsigned delay)
{
  IOSleep(delay * 1000);
  char text[2200];
  int used = snprintf(text, sizeof(text),
                      "NATIVE_EMMC media report published=%u reads=%llu failures=%llu\n",
                      native_emmc_blocks_published,
                      (unsigned long long)native_emmc_block_reads,
                      (unsigned long long)native_emmc_block_failures);
  for (unsigned index = 0; index < gWindowCount; ++index) {
    uint8_t sector[1024] = {};
    uint32_t failure = 0;
    if (gControllerLock) {
      IOLockLock(gControllerLock);
    }
    bool ok = readBlocks(gControllerBase, gWindowLba[index], 2, sector, &failure);
    if (gControllerLock) {
      IOLockUnlock(gControllerLock);
    }
    used += snprintf(text + used, sizeof(text) - used,
                     "window %u lba=%llu bytes=%llu read=%u failure=%u "
                     "first=%02x%02x%02x%02x gpt=%02x%02x%02x%02x\n",
                     index, (unsigned long long)gWindowLba[index],
                     (unsigned long long)gWindowBytes[index], ok ? 1U : 0U, failure,
                     sector[0], sector[1], sector[2], sector[3],
                     sector[512], sector[513], sector[514], sector[515]);
  }
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSIterator *iterator = matching ? IOService::getMatchingServices(matching) : nullptr;
  unsigned count = 0;
  while (iterator && used < int(sizeof(text)) - 200) {
    IOService *media = OSDynamicCast(IOService, iterator->getNextObject());
    if (!media) {
      break;
    }
    OSString *uuid = OSDynamicCast(OSString, media->getProperty("UUID"));
    OSString *bsd = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
    OSString *content = OSDynamicCast(OSString, media->getProperty("Content"));
    OSNumber *size = OSDynamicCast(OSNumber, media->getProperty("Size"));
    bool whole = false;
    OSBoolean *wholeProperty = OSDynamicCast(OSBoolean, media->getProperty("Whole"));
    if (wholeProperty) {
      whole = wholeProperty->isTrue();
    }
    used += snprintf(text + used, sizeof(text) - used, "media %u %s %s size=%llx whole=%u uuid=%s\n",
                     count++, bsd ? bsd->getCStringNoCopy() : "-",
                     content ? content->getCStringNoCopy() : "-",
                     size ? size->unsigned64BitValue() : 0ULL, whole ? 1U : 0U,
                     uuid ? uuid->getCStringNoCopy() : "-");
  }
  OSSafeReleaseNULL(iterator);
  OSSafeReleaseNULL(matching);
  panic("%s", text);
}

static void publishThread(void *, wait_result_t)
{
  for (unsigned position = 0; position < gPublicationCount; ++position) {
    unsigned index = gPublicationOrder[position];
    NativeEmmcBlock *device = gPendingDevice[index];
    if (!device->start(gPendingProvider)) {
      panic("NATIVE_EMMC window start failed: %s", device->windowLabel());
    }
    IOLog("NativeEmmc: published %s\n", device->windowLabel());
  }
  unsigned media = 0;
  PE_parse_boot_argn("native-emmc-media", &media, sizeof(media));
  if (media) {
    unsigned delay = 2;
    PE_parse_boot_argn("native-emmc-media-delay", &delay, sizeof(delay));
    reportMedia(delay);
  }
  gPendingProvider->release();
  /* Reuse publish thread as a low-overhead 50 ms idle clock-gating monitor */
  while (emmcPmEnabled() && gControllerBase && gControllerLock) {
    IOSleep(CONFIG_XNU_DW_EMMC_PM_IDLE_MS);
    if (__atomic_load_n(&gEmmcHighPrioInFlight, __ATOMIC_RELAXED) == 0U && !gEmmcClkGated) {
      IOLockLock(gControllerLock);
      emmcGateClockIfIdle(gControllerBase);
      IOLockUnlock(gControllerLock);
    }
  }
}

static bool buildPublicationPlan(const EmmcLayout *layout)
{
  unsigned system = layout->windows, os = layout->windows;
  for (unsigned index = 0; index < layout->windows; ++index) {
    if (!strcmp(layout->window[index].name, "SystemOS")) {
      system = index;
    }
    if (!strcmp(layout->window[index].name, "OS")) {
      os = index;
    }
  }
  if (system == layout->windows || os == layout->windows) {
    return false;
  }
  gPublicationOrder[0] = system;
  gPublicationCount = 1;
  for (unsigned index = 0; index < layout->windows; ++index) {
    if (index != system && index != os) {
      gPublicationOrder[gPublicationCount++] = index;
    }
  }
  gPublicationOrder[gPublicationCount++] = os;
  return true;
}

bool NativeEmmc::startRoot(IOService *provider)
{
  write32(fBase, MSDC_CFG, read32(fBase, MSDC_CFG) | MSDC_CFG_MODE | MSDC_CFG_PIO);
  {
    uint32_t bwBeforeBits = (read32(fBase, SDC_CFG) >> SDC_CFG_BUSWIDTH_SHIFT) & 3U;
    uint32_t bwBefore = (bwBeforeBits == 2U) ? 8U : ((bwBeforeBits == 1U) ? 4U : 1U);
    uint32_t swResp = 0;
    uint32_t busWidth = upgradeBusWidth(fBase, &swResp);
    EmmcSpeedResult speed = { "SDR", 0, 0, 0, 0, false };
    if (busWidth == 8U) {
      speed = upgradeEmmcSpeed(fBase, fTop);
    }
    bool ddrOk = speed.ddr;

    uint32_t pioUs = 0, pioKBs = 0, pioFail = 0;
    static uint8_t refHead[4096];
    bool haveRef = false;
    uint8_t *benchBuf = static_cast<uint8_t *>(IOMalloc(kTransferBytes));
    if (benchBuf) {
      uint64_t t0 = emmcNowUs();
      bool ok = readBlocks(fBase, kUserdataLba, kTransferBlocks, benchBuf, &pioFail);
      uint64_t dt = emmcNowUs() - t0;
      pioUs = static_cast<uint32_t>(dt > 0xffffffffULL ? 0xffffffffULL : dt);
      if (ok && dt > 0) {
        pioKBs = static_cast<uint32_t>((static_cast<uint64_t>(kTransferBytes) * 1000ULL) / dt);
        memcpy(refHead, benchBuf, sizeof(refHead));
        haveRef = true;
      }
      IOFree(benchBuf, kTransferBytes);
    }

    // Attempt Basic DMA self-test using a <4 GiB physically contiguous bounce buffer.
    uint32_t dmaUs = 0, dmaKBs = 0, dmaFail = 0;
    const uint32_t trySizes[2] = { kDmaMaxBytes, 65536U };
    for (unsigned s = 0; s < 2 && !gDmaDesc; ++s) {
      IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
          kernel_task, static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous), trySizes[s], 0xffffffffULL);
      if (!desc) {
        continue;
      }
      if (desc->prepare(kIODirectionInOut) == kIOReturnSuccess) {
        IOByteCount segLen = 0;
        IOPhysicalAddress phys = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        uint8_t *virt = static_cast<uint8_t *>(desc->getBytesNoCopy());
        if (virt && phys && segLen >= trySizes[s] && phys + trySizes[s] <= 0x100000000ULL) {
          gDmaDesc = desc;
          gDmaVirt = virt;
          gDmaPhys = static_cast<uint64_t>(phys);
          gDmaBlocks = trySizes[s] / kBlockSize;
          break;
        }
        desc->complete(kIODirectionInOut);
      }
      desc->release();
    }

    if (gDmaDesc && haveRef) {
      // Switch controller to DMA mode and verify bit-exact + 1 MiB throughput.
      write32(fBase, MSDC_CFG, (read32(fBase, MSDC_CFG) | MSDC_CFG_MODE) & ~MSDC_CFG_PIO);
      uint64_t t0 = emmcNowUs();
      bool allOk = true;
      bool matchOk = true;
      uint32_t doneBlk = 0;
      while (doneBlk < kTransferBlocks) {
        uint32_t chunk = kTransferBlocks - doneBlk;
        if (chunk > gDmaBlocks) {
          chunk = gDmaBlocks;
        }
        if (!readBlocksDma(fBase, kUserdataLba + doneBlk, chunk, gDmaVirt, gDmaPhys, &dmaFail)) {
          allOk = false;
          break;
        }
        if (doneBlk == 0 && memcmp(refHead, gDmaVirt, sizeof(refHead)) != 0) {
          matchOk = false;
          dmaFail = 9;
          break;
        }
        doneBlk += chunk;
      }
      uint64_t dt = emmcNowUs() - t0;
      dmaUs = static_cast<uint32_t>(dt > 0xffffffffULL ? 0xffffffffULL : dt);
      if (allOk && matchOk && dt > 0) {
        dmaKBs = static_cast<uint32_t>((static_cast<uint64_t>(kTransferBytes) * 1000ULL) / dt);
        gUseDma = true;
      } else {
        gUseDma = false;
        resetController(fBase);
      }
    }

    Registers r = snapshot(fBase);
    uint32_t ckdiv = (r.cfg >> 8) & 0xfffU;
    uint32_t ckmod = (r.cfg >> 20) & 0x3U;
    uint32_t hs400ck = (r.cfg & MSDC_CFG_HS400_CK_MODE) ? 1U : 0U;
    if (native_musb_log_printf) {
      native_musb_log_printf(
          "[EMMC] mode=%s(ext=0x%02x dly=%u/%u ds=0x%x) cfg=%08x(ckmod=%u ckdiv=%u hs400=%u) sdccfg=%08x(bw=%u->%u ddr=%u) | pio=%u.%uMB/s(%uus f=%u) | dma=%u.%uMB/s(%uus ok=%u f=%u buf=%uK)\n",
          speed.modeName, speed.extCsdType, speed.tuneDelay, speed.tuneWidth, speed.dsTune,
          r.cfg, ckmod, ckdiv, hs400ck, r.sdcCfg, bwBefore, busWidth, ddrOk ? 1U : 0U,
          pioKBs / 1000U, (pioKBs % 1000U) / 100U, pioUs, pioFail,
          dmaKBs / 1000U, (dmaKBs % 1000U) / 100U, dmaUs, gUseDma ? 1U : 0U, dmaFail,
          (gDmaBlocks * kBlockSize) >> 10);
    }
    IOLog("NativeEmmc: mode=%s bw=%u->%u ddr=%u pio=%u.%uMB/s dma=%u.%uMB/s(ok=%u f=%u)\n",
          speed.modeName, bwBefore, busWidth, ddrOk ? 1U : 0U,
          pioKBs / 1000U, (pioKBs % 1000U) / 100U,
          dmaKBs / 1000U, (dmaKBs % 1000U) / 100U, gUseDma ? 1U : 0U, dmaFail);
  }
  EmmcLayout *layout = static_cast<EmmcLayout *>(IOMalloc(sizeof(EmmcLayout)));
  if (!layout || !findEmmcLayout(fBase, layout)) {
    panic("NATIVE_EMMC root manifest read failed");
  }
  if (layout->manifestStatus != 0) {
    panic("NATIVE_EMMC root manifest rejected status=%u magic=%08x %08x windows=%u",
          layout->manifestStatus, layout->magic0, layout->magic1, layout->windows);
  }
  if (!buildPublicationPlan(layout)) {
    panic("NATIVE_EMMC root windows require distinct OS and SystemOS");
  }
  gControllerLock = IOLockAlloc();
  if (!gControllerLock) {
    panic("NATIVE_EMMC controller lock allocation failed");
  }
  gControllerBase = fBase;

  // Attach MT6768 MSDC0 GIC SPI 100 (INTID 132, active-LOW -> invert intpol bit 4).
  uint32_t emmcIrqArg = 1U;
  (void)PE_parse_boot_argn("emmc-irq", &emmcIrqArg, sizeof(emmcIrqArg));
  if (emmcIrqArg != 0U && armcpu_spi_attach && gUseDma) {
    gIrqLock = IOLockAlloc();
    uintptr_t intpolPage = mapPhys(kIntpolPageBase, kIntpolPageBytes, fIntpolMap);
    if (gIrqLock && intpolPage) {
      write32(fBase, MSDC_INTEN, 0U);
      clearStatus(fBase, 0xffffffffU);
      uint32_t before = read32(intpolPage, kIntpolMsdc0Offset);
      uint32_t after = before | kIntpolMsdc0Mask;
      write32(intpolPage, kIntpolMsdc0Offset, after);
      __asm__ volatile("dsb sy" ::: "memory");
      gIrqBase = fBase;
      uint32_t rb = 0;
      uint64_t router = 0;
      IOReturn irc = armcpu_spi_attach(kMsdc0SpiIntid, /*edge=*/false,
                                       &msdcIrqHandler, nullptr, &rb, &router);
      if (irc == kIOReturnSuccess) {
        __atomic_store_n(&gIrqReady, 1U, __ATOMIC_RELEASE);
        if (native_musb_log_printf) {
          native_musb_log_printf(
              "[EMMC-IRQ] attached intid=%u intpol=%08x->%08x gic_rb=%04x router=%llx\n",
              kMsdc0SpiIntid, before, after, rb, static_cast<unsigned long long>(router));
        }
      } else if (native_musb_log_printf) {
        native_musb_log_printf("[EMMC-IRQ] attach intid=%u failed 0x%x -> polling\n",
                               kMsdc0SpiIntid, static_cast<unsigned>(irc));
      }
    }
  }
  gWindowCount = layout->windows;
  gPendingProvider = this;
  for (unsigned index = 0; index < layout->windows; ++index) {
    NativeEmmcBlock *device = OSTypeAlloc(NativeEmmcBlock);
    uint64_t lba = kUserdataLba + layout->window[index].offset / 512;
    if (!device || !device->init(static_cast<OSDictionary *>(nullptr)) ||
        !device->configure(layout->window[index].name, lba, layout->window[index].size) ||
        !device->attach(this)) {
      panic("NATIVE_EMMC window configure failed: %s", layout->window[index].name);
    }
    gPendingDevice[index] = device;
    gWindowLba[index] = lba;
    gWindowBytes[index] = layout->window[index].size;
  }
  IOFree(layout, sizeof(EmmcLayout));

  retain();
  thread_t thread = nullptr;
  if (kernel_thread_start(publishThread, this, &thread) != KERN_SUCCESS) {
    release();
    panic("NATIVE_EMMC publisher thread creation failed");
  }
  thread_deallocate(thread);
  return true;
}

IOService *NativeEmmc::probe(IOService *provider, SInt32 *score)
{
  native_emmc_probe_calls = native_emmc_probe_calls + 1;
  if (!OSDynamicCast(IOPlatformExpertDevice, provider)) {
    return nullptr;
  }
  native_emmc_matched = 1;
  if (score) {
    *score = 500;
  }
  return this;
}

bool NativeEmmc::start(IOService *provider)
{
  if (!IOService::start(provider)) {
    return false;
  }

  unsigned probe = 0;
  unsigned root = 0;
  PE_parse_boot_argn("native-emmc-probe", &probe, sizeof(probe));
  PE_parse_boot_argn("native-emmc-root", &root, sizeof(root));
  if (!probe && !root) {
    return true;
  }
  native_emmc_probe_requested = probe ? probe : root;

  fBase = mapPhys(kMsdcBase, kMsdcSize, fBaseMap);
  fTop = mapPhys(kMsdcTop, kMsdcSize, fTopMap);
  if (!fBase || !fTop) {
    panic("NATIVE_EMMC map failed base=%p top=%p", (void *)fBase, (void *)fTop);
  }

  Registers r = snapshot(fBase);
  if (probe == 1) {
    panic("NATIVE_EMMC registers\n"
          "cfg=%08x ps=%08x int=%08x fifo=%08x\n"
          "sdccfg=%08x sdcsts=%08x csts=%08x emmccfg0=%08x\n"
          "top0=%08x top1=%08x lba=%llu",
          r.cfg, r.ps, r.intStatus, r.fifo, r.sdcCfg, r.sdcSts, r.csts, r.emmcCfg0,
          read32(fTop, 0), read32(fTop, 4), (unsigned long long)kUserdataLba);
  }

  if (probe == 2) {
    write32(fBase, MSDC_CFG, read32(fBase, MSDC_CFG) | MSDC_CFG_MODE | MSDC_CFG_PIO);
    uint8_t block[kBlockSize] = {};
    uint32_t failure = 0;
    bool ok = readBlocks(fBase, kUserdataLba, 1, block, &failure);
    if (!ok) {
      panic("NATIVE_EMMC read failed failure=%u\n"
            "cfg=%08x ps=%08x int=%08x fifo=%08x\n"
            "sdccfg=%08x sdcsts=%08x csts=%08x emmccfg0=%08x\n"
            "resp0=%08x lba=%llu",
            failure, r.cfg, r.ps, r.intStatus, r.fifo, r.sdcCfg, r.sdcSts, r.csts, r.emmcCfg0,
            read32(fBase, SDC_RESP0), (unsigned long long)kUserdataLba);
    }

    bool magic = true;
    const char expected[8] = { 'S', 'H', 'N', 'G', 'R', 'O', 'O', 'T' };
    for (unsigned i = 0; i < sizeof(expected); i++) {
      if (block[i] != static_cast<uint8_t>(expected[i])) {
        magic = false;
      }
    }
    panic("NATIVE_EMMC read ok magic=%u\n"
          "%02x %02x %02x %02x %02x %02x %02x %02x\n"
          "%02x %02x %02x %02x %02x %02x %02x %02x\n"
          "lba=%llu cfg=%08x fifo=%08x",
          magic ? 1U : 0U,
          block[0], block[1], block[2], block[3], block[4], block[5], block[6], block[7],
          block[8], block[9], block[10], block[11], block[12], block[13], block[14], block[15],
          (unsigned long long)kUserdataLba, r.cfg, r.fifo);
  }

  if (root) {
    return startRoot(provider);
  }
  return true;
}

void NativeEmmc::stop(IOService *provider)
{
  IOService::stop(provider);
}