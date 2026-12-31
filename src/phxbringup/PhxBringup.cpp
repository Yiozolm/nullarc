//
//  PhxBringup.cpp — Phoenix (Radeon 780M: Hawk Point 1002:1900, Phoenix1 1002:15bf) bring-up kext, step E1.
//
//  Publishes the service the RADV Darwin backend opens (class PhxBringup, user client type 'N48N')
//  and answers ABI v1 selectors 0..8 with the same rules as Mesa's in-process mock kext
//  (src/amd/common/darwin/ac_darwin_mock.c): buffers are kernel/user shared system memory,
//  GPU VA mappings are bookkeeping only, and Submit retires at once without touching the GPU.
//  E1 proves the IOKit transport end to end; E3/E4 put the GPU behind the same calls.
//
//  Boot-arg -phxbringupoff disables it. ReadRegs (MMIO read) is root-only; nothing else touches hardware.
//

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include <kern/thread_call.h>
#include <kern/clock.h>

#include "PhxNativeABI.h"
#include "PhxGpuBoot.h"
#include "PhxGpuQueue.h"
#include "PhxPendingFences.h"
#include "PhxRange.h"

#define PHX_KEXT_BUILD 44u

// debug.phxbos_flush: how a client's BOs are made coherent around each submission and each completed wait.
// 2 = clflush every line (the bring-up way), 1 = clflushopt (the same lines, pipelined), 0 = none (the GPU maps system
// memory snooped, kPteSysFlags). With clflush, WindowServer spent ~73% of its CPU here and composited ~13 fps; with
// none, 41 fps and no artifacts (2026-10-20), hence the default.
static int gBosFlush = 0;
static volatile SInt64 gBosFlushBytes;
SYSCTL_INT(_debug, OID_AUTO, phxbos_flush, CTLFLAG_RW | CTLFLAG_LOCKED, &gBosFlush, 0,
           "BO cache maintenance per submit/wait: 0 none, 1 clflushopt, 2 clflush");
SYSCTL_QUAD(_debug, OID_AUTO, phxbos_flush_bytes, CTLFLAG_RD | CTLFLAG_LOCKED, (SInt64 *)&gBosFlushBytes,
            "bytes of BOs flushed from the CPU caches");
// debug.phx_hang_ms: a queue holding work whose fence has not moved for this long gets the waves of its oldest
// submission's VMID killed (Linux's gfx_v11_0_ring_soft_recovery), and every wave if it still stands half as long
// again; 0 turns it off. One hung app (Geekbench's OpenCL Feature Matching, 2026-10-26) otherwise froze WindowServer
// until its watchdog took the session down; a spinning wave killed this way by hand freed the queue in place.
static int gHangMs = 3000;
static volatile SInt32 gHangKills;
static volatile SInt64 gHangTicks;
SYSCTL_INT(_debug, OID_AUTO, phx_hang_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &gHangMs, 0,
           "ms without progress before a hung submission's waves are killed (0 off)");
SYSCTL_INT(_debug, OID_AUTO, phx_hang_kills, CTLFLAG_RD | CTLFLAG_LOCKED, (int *)&gHangKills, 0,
           "hung submissions whose waves were killed");
SYSCTL_QUAD(_debug, OID_AUTO, phx_hang_ticks, CTLFLAG_RD | CTLFLAG_LOCKED, (SInt64 *)&gHangTicks,
            "on-demand hang-watchdog ticks fired (0/s when queues and retiring clients are idle)");
// GC 11.0.1 registers (segment 0 base 0x1260, segment 1 base 0xa000)
static constexpr uint32_t kRegSqCmd = 0x1260 + 0x111b, kRegRlcSafeMode = 0xa000 + 0x0980;
static constexpr uint32_t kRegRlcPgCntl = 0xa000 + 0x4c43;
static constexpr uint32_t kRegRlcCgttMgcgOverride = 0xa000 + 0x4c48;
static constexpr uint32_t kRegRlcCgcgCglsCtrl = 0xa000 + 0x4c49;
static constexpr uint32_t kRegRlcCgcgCglsCtrl3d = 0xa000 + 0x4cc5;
static constexpr uint32_t kRegRlcPgDelay3 = 0xa000 + 0x4c78;
static constexpr uint32_t kRegCpRbWptrPollCntl = 0x1260 + 0x0f62;
static constexpr uint32_t kRegCpIntCntl = 0x1260 + 0x1de9;
static constexpr uint32_t kRegCpDeviceId = 0x1260 + 0x1deb;
static constexpr uint32_t kRegCpMecDoorbellRangeLower = 0x1260 + 0x1dfc;
static constexpr uint32_t kRegCpMecDoorbellRangeUpper = 0x1260 + 0x1dfd;
static constexpr uint32_t kRegCpIntCntlRing0 = 0x1260 + 0x1e0a;
static constexpr uint32_t kRegCpMe1Pipe0IntCntl = 0x1260 + 0x1e25;
static constexpr uint32_t kRegSdma0RlcCgcgCtrl = 0x1260 + 0x005c;
// MMHUB 3.0.1 (segment 1 base 0x1a000): MC MGCG (bit 18) + MC LS (bit 19)
static constexpr uint32_t kRegMmAtcL2MiscCg = 0x1a000 + 0x06cd;
// OSSSYS 6.0.1 IH v6.0 registers (segment 0 base 0x10a0, verified against Linux osssys_6_0_0 & Phoenix regtrace)
static constexpr uint32_t kRegIhRbCntl          = 0x10a0 + 0x0080; // 0x1120
static constexpr uint32_t kRegIhRbBase          = 0x10a0 + 0x0081; // 0x1121
static constexpr uint32_t kRegIhRbBaseHi        = 0x10a0 + 0x0082; // 0x1122
static constexpr uint32_t kRegIhRbRptr          = 0x10a0 + 0x0083; // 0x1123
static constexpr uint32_t kRegIhRbWptr          = 0x10a0 + 0x0084; // 0x1124
static constexpr uint32_t kRegIhRbWptrAddrHi    = 0x10a0 + 0x0085; // 0x1125
static constexpr uint32_t kRegIhRbWptrAddrLo    = 0x10a0 + 0x0086; // 0x1126
static constexpr uint32_t kRegIhDoorbellRptr    = 0x10a0 + 0x0087; // 0x1127
static constexpr uint32_t kRegIhRbCntlRing1     = 0x10a0 + 0x008c; // 0x112c
static constexpr uint32_t kRegIhIntFloodCntl    = 0x10a0 + 0x00d5; // 0x1175
static constexpr uint32_t kRegIhStormClientList = 0x10a0 + 0x00da; // 0x117a
static constexpr uint32_t kRegIhMsiStormCtrl    = 0x10a0 + 0x00f1; // 0x1191
// VRAM placement for IH v6.0 ring (64 KiB) + WPTR writeback (4 KiB): above PhxAMDFB DCN GART [80M..80M+260K), below 128M TMR
static constexpr uint64_t kIhRingOff            = 0x05050000ull;
static constexpr uint32_t kIhRingBytes          = 0x00010000u;     // 64 KiB (RB_SIZE = log2(65536/4) = 14)
static constexpr uint32_t kIhRingMask           = kIhRingBytes - 1u;
static constexpr uint64_t kIhWptrOff            = 0x05060000ull;
static constexpr uint32_t kCpEopIntMask         = 0x84000000u;     // GENERIC0_INT_ENABLE (bit 31) | TIME_STAMP_INT_ENABLE (bit 26)
// NBIO 7.7 RCC_DOORBELL_APER_EN (base[2] 0xd20 + 0xc0), bit 0: full.sh sets it, a GPU power loss resets it.
// Outside GC, so it can be read after a wake before knowing whether GC still has power.
static constexpr uint32_t kRegDoorbellAperEn    = 0x0de0;
// Clock gating outside GC that Linux turns on for GC 11.0.1 (soc21.c cg_flags) and setCgPgEnabled() does not cover. Bases
// from the IP discovery dump, offsets and masks from the asic_reg headers, before and after values from the Linux trace
// (hardware/dumps/firebat_u6c). NBIO's registers lie past the MMIO BAR: byte addresses for NBIO's INDEX2/DATA2 pair.
static constexpr uint32_t kRegAthubMiscCntl     = 0x0c00 + 0x00d7;   // ATHUB 3.0.1
static constexpr uint32_t kRegHdpMemPowerCtrl   = 0x0f20 + 0x00d4;   // HDP 5.2.1
static constexpr uint32_t kRegHdpClkCntl        = 0x0f20 + 0x00d8;
static constexpr uint32_t kRegIhClkCtrl         = 0x10a0 + 0x00db;   // OSSSYS 6.0.1
static constexpr uint32_t kRegPcieIndex2        = 0x000e, kRegPcieData2 = 0x000f;   // BIF_BX0
static constexpr uint32_t kSmnBifCpmControl     = (0x4040000u + 0x420118u) * 4u;    // NBIO 7.7.0, segment 5
static constexpr uint32_t kSmnBifPcieCntl2      = (0x4040000u + 0x42001cu) * 4u;
static constexpr uint32_t kSmnBifTxPowerCtrl1   = (0x4040000u + 0x420187u) * 4u;
static constexpr uint32_t kAthubCgMask          = 0x000000C0u;   // CG_ENABLE | CG_MEM_LS_ENABLE
static constexpr uint32_t kHdpClkOverrideMask   = 0xFC000000u;   // the six SOFT_OVERRIDE bits, 1 = not gated
static constexpr uint32_t kHdpMemClkOverrides   = 0x0C000000u;   // ATOMIC_MEM | RC_MEM of them
static constexpr uint32_t kHdpMemPowerEnMask    = 0x000F000Fu;   // CTRL_EN, LS_EN, DS_EN, SD_EN, for ATOMIC and RC
static constexpr uint32_t kHdpMemLightSleep     = 0x00030003u;   // CTRL_EN | LS_EN
static constexpr uint32_t kIhClkOverrideMask    = 0xF8000000u;   // the five SOFT_OVERRIDE bits Linux clears
static constexpr uint32_t kBifCpmGateMask       = 0x000001E3u;   // LCLK, TXCLK (DYN, LCNT, REGS, PRBS), REFCLK_REGS
static constexpr uint32_t kBifSlvMemLs          = 0x00010000u;
static constexpr uint32_t kBifTxMemLs           = 0x00000009u;   // MST_MEM_LS_EN | REPLAY_MEM_LS_EN
enum : uint32_t { kIpCgAthub = 1u, kIpCgHdp = 2u, kIpCgNbio = 4u, kIpCgIh = 8u, kIpCgAll = 15u };

class PhxBringup;
static PhxBringup *gPhxBringup = nullptr;
static int gGfxOffEnable = 0;
static int gGfxOffDelayMs = 150;
static int gGfxOffActive = 0;
static SInt64 gGfxOffEntries = 0;
static SInt64 gGfxOffExits = 0;
static int gGfxOffDrainUs = 0;
static SInt64 gGfxOffDrainArms = 0;
static SInt64 gGfxOffUs = 0;
static SInt64 gGfxOffExitUs = 0;
static int gGfxOffExitUsMax = 0;
static SInt64 gIrqEopLost = 0;
static int gCgPgState = 0;
static int gIpCg = 0;
static int gWaitSpinUs = 50;
static volatile int gFenceIrq = 0;
static int gIrqState = 0;
static int gPmState = 1;
static volatile SInt32 gPmCycles = 0;
static int gFwSnapshot = 0, gGpuBootStep = 0, gGpuBootMs = 0, gGpuRebuilds = 0;
static int gIrqLastWptr = 0;
static SInt64 gIrqCount = 0;
static SInt64 gIrqWakeups = 0;
static SInt64 gIrqPolls = 0;
static SInt64 gIrqOverflows = 0;
static volatile int gAsyncRetire = 0;
static volatile int gVmHuge = 0;
static SInt64 gBoAsyncFreed = 0;
static SInt64 gVaAsyncUnmaps = 0;
static SInt64 gBoSyncWaits = 0;
static SInt64 gAsyncPending = 0;
static SInt64 gVmMapPages = 0;
static SInt64 gVmFragPages = 0;
static SInt64 gVmHuge2m = 0;
static SInt64 gVmMapUsLast = 0;
static SInt64 gVmMapUsTotal = 0;

static int phx_gfxoff_sysctl SYSCTL_HANDLER_ARGS;
static int phx_cgpg_sysctl SYSCTL_HANDLER_ARGS;
static int phx_ip_cg_sysctl SYSCTL_HANDLER_ARGS;
static int phx_fence_irq_sysctl SYSCTL_HANDLER_ARGS;
static int phx_pm_cycle_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phx_gfxoff, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phx_gfxoff_sysctl, "I",
            "1 = enable kernel-managed GC 11.0.1 GFXOFF when GPU queues are idle, 0 = force awake");
SYSCTL_INT(_debug, OID_AUTO, phx_gfxoff_delay_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &gGfxOffDelayMs, 0,
           "idle debounce in ms before sending AllowGfxOff (20..5000)");
SYSCTL_INT(_debug, OID_AUTO, phx_gfxoff_active, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffActive, 0,
           "1 while AllowGfxOff is currently asserted to SMU");
SYSCTL_QUAD(_debug, OID_AUTO, phx_gfxoff_entries, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffEntries,
            "count of AllowGfxOff transitions sent to SMU");
SYSCTL_QUAD(_debug, OID_AUTO, phx_gfxoff_exits, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffExits,
            "count of DisallowGfxOff transitions sent to SMU");
SYSCTL_PROC(_debug, OID_AUTO, phx_cgpg, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phx_cgpg_sysctl, "I",
            "1 = apply Linux GC 11.0.1 CGCG+CGLS+3D+MGCG+FGCG+RLC_PG_CNTL, 0 = restore defaults");
SYSCTL_PROC(_debug, OID_AUTO, phx_ip_cg, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phx_ip_cg_sysctl, "I",
            "clock gating outside GC, a sum of 1 = ATHUB, 2 = HDP, 4 = NBIO, 8 = IH; 0 = as found at boot");
SYSCTL_INT(_debug, OID_AUTO, phx_gfxoff_drain_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gGfxOffDrainUs, 0,
           "GFXOFF this many us (500..20000) after the interrupt that empties the queues; 0 = only after phx_gfxoff_delay_ms");
SYSCTL_QUAD(_debug, OID_AUTO, phx_gfxoff_drain_arms, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffDrainArms,
            "times an interrupt found the queues empty and shortened the wait for GFXOFF");
SYSCTL_QUAD(_debug, OID_AUTO, phx_gfxoff_us, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffUs,
            "total microseconds between AllowGfxOff and the next DisallowGfxOff");
SYSCTL_QUAD(_debug, OID_AUTO, phx_gfxoff_exit_us, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffExitUs,
            "total microseconds spent in DisallowGfxOff, which every submission after a GFXOFF waits for");
SYSCTL_INT(_debug, OID_AUTO, phx_gfxoff_exit_us_max, CTLFLAG_RD | CTLFLAG_LOCKED, &gGfxOffExitUsMax, 0,
           "longest DisallowGfxOff in microseconds");
SYSCTL_QUAD(_debug, OID_AUTO, phx_irq_eop_lost, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqEopLost,
            "GFXOFF exits that found the EOP interrupt enables cleared and set them again");
SYSCTL_INT(_debug, OID_AUTO, phx_wait_spin_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gWaitSpinUs, 0,
           "short busy-poll threshold (us) in doWaitSeq before sleeping (0..1000)");
SYSCTL_PROC(_debug, OID_AUTO, phx_fence_irq, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phx_fence_irq_sysctl, "I",
            "1 = enable IH v6.0 hardware MSI fence interrupts in doWaitSeq (0 = polling fallback)");
SYSCTL_PROC(_debug, OID_AUTO, phx_pm_cycle, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phx_pm_cycle_sysctl, "I",
            "write 1 = run the driver's sleep and wake paths once with the GPU powered; reads the wakes completed");
SYSCTL_INT(_debug, OID_AUTO, phx_fw_snapshot, CTLFLAG_RD | CTLFLAG_LOCKED, &gFwSnapshot, 0,
           "1 = the kernel holds the GPU firmware and can rebuild the GPU after a power loss");
SYSCTL_INT(_debug, OID_AUTO, phx_gpu_boot_step, CTLFLAG_RD | CTLFLAG_LOCKED, &gGpuBootStep, 0,
           "how far the kernel's last GPU bring-up got (PhxBootStep: 17 = done, 0 = none yet)");
SYSCTL_INT(_debug, OID_AUTO, phx_gpu_boot_ms, CTLFLAG_RD | CTLFLAG_LOCKED, &gGpuBootMs, 0, "and how long it took");
SYSCTL_INT(_debug, OID_AUTO, phx_gpu_rebuilds, CTLFLAG_RD | CTLFLAG_LOCKED, &gGpuRebuilds, 0,
           "wakes after which the GPU had lost its power and was brought up again");
SYSCTL_INT(_debug, OID_AUTO, phx_pm_state, CTLFLAG_RD | CTLFLAG_LOCKED, &gPmState, 0,
           "1 = awake, 0 = asleep, -1 = the GPU lost its state over a sleep (reboot to use it again)");
SYSCTL_INT(_debug, OID_AUTO, phx_irq_state, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqState, 0,
           "IH v6.0 MSI fence interrupt status (0=off, 1=active, <0=error)");
SYSCTL_QUAD(_debug, OID_AUTO, phx_irq_count, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqCount,
            "total GPU hardware MSI interrupts handled by IH v6.0");
SYSCTL_QUAD(_debug, OID_AUTO, phx_irq_wakeups, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqWakeups,
            "doWaitSeq waits woken early by IH v6.0 MSI interrupt");
SYSCTL_QUAD(_debug, OID_AUTO, phx_irq_polls, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqPolls,
            "doWaitSeq waits that fell back to 2 ms deadline while fence IRQ was active");
SYSCTL_QUAD(_debug, OID_AUTO, phx_irq_overflows, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqOverflows,
            "IH v6.0 ring buffer overflows recovered");
SYSCTL_INT(_debug, OID_AUTO, phx_irq_last_wptr, CTLFLAG_RD | CTLFLAG_LOCKED, &gIrqLastWptr, 0,
           "latest IH v6.0 WPTR byte offset observed in ISR");
SYSCTL_INT(_debug, OID_AUTO, phx_async_retire, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&gAsyncRetire, 0,
           "1 = defer busy BO free / VA unmap until GPU fence retires (0 = synchronous waitIdle)");
SYSCTL_INT(_debug, OID_AUTO, phx_vm_huge, CTLFLAG_RW | CTLFLAG_LOCKED, (int *)&gVmHuge, 0,
           "GPUVM large pages: 0 = 4 KiB PTEs, 1 = PTE_FRAG L1 coalescing, 2 = PTE_FRAG + 2 MiB PDB0 PDE_PTE");
SYSCTL_QUAD(_debug, OID_AUTO, phx_bo_async_freed, CTLFLAG_RD | CTLFLAG_LOCKED, &gBoAsyncFreed,
            "BO frees deferred asynchronously without stalling GPU pipeline");
SYSCTL_QUAD(_debug, OID_AUTO, phx_va_async_unmaps, CTLFLAG_RD | CTLFLAG_LOCKED, &gVaAsyncUnmaps,
            "VA unmaps deferred asynchronously without stalling GPU pipeline");
SYSCTL_QUAD(_debug, OID_AUTO, phx_bo_sync_waits, CTLFLAG_RD | CTLFLAG_LOCKED, &gBoSyncWaits,
            "BO free / VA unmap / VA collision calls that waited for GPU fence");
SYSCTL_QUAD(_debug, OID_AUTO, phx_async_pending, CTLFLAG_RD | CTLFLAG_LOCKED, &gAsyncPending,
            "currently pending deferred BO frees and VA unmaps awaiting fence retirement");
SYSCTL_QUAD(_debug, OID_AUTO, phx_vm_map_pages, CTLFLAG_RD | CTLFLAG_LOCKED, &gVmMapPages,
            "total 4 KiB pages mapped by vmMap()");
SYSCTL_QUAD(_debug, OID_AUTO, phx_vm_frag_pages, CTLFLAG_RD | CTLFLAG_LOCKED, &gVmFragPages,
            "4 KiB pages mapped with PTE_FRAG >= 1 (L1 TLB coalesced)");
SYSCTL_QUAD(_debug, OID_AUTO, phx_vm_huge_2m, CTLFLAG_RD | CTLFLAG_LOCKED, &gVmHuge2m,
            "2 MiB contiguous ranges mapped as huge pages (PDB0 PDE_PTE or FRAG=9)");
SYSCTL_QUAD(_debug, OID_AUTO, phx_vm_map_us, CTLFLAG_RD | CTLFLAG_LOCKED, &gVmMapUsLast,
            "duration in microseconds of the most recent vmMap() call");
SYSCTL_QUAD(_debug, OID_AUTO, phx_vm_map_us_total, CTLFLAG_RD | CTLFLAG_LOCKED, &gVmMapUsTotal,
            "cumulative microseconds spent inside vmMap()");
static volatile UInt32 gSysctlUp;

// psp_gfx_rb_frame (64 B) — the ring entry the PSP reads. Only 5 fields are set; the rest stay zero
// (Linux amdgpu_psp.c:3485: a non-zero cmd_buf_size makes the PSP silently drop the frame).
struct PhxGfxRbFrame {
    uint32_t cmd_buf_addr_lo, cmd_buf_addr_hi, cmd_buf_size;
    uint32_t fence_addr_lo, fence_addr_hi, fence_value;
    uint32_t sid_lo, sid_hi;
    uint8_t vmid, frame_type, reserved1[2];
    uint32_t reserved2[7];
} __attribute__((packed));
static_assert(sizeof(PhxGfxRbFrame) == 64, "PhxGfxRbFrame must be 64 B");

// Canned "phoenix" table (Mesa amdgpu_devices.c): GB_ADDR_CONFIG and GC 11.0.1.
static constexpr uint32_t kGbAddrConfig = 0x00000242;
static constexpr uint32_t kGcVersion = (11u << 16) | (0u << 8) | 1u;

// Pools reported to RADV. E1 backs every BO with system memory, so these are budgets, not hardware:
// BAR0 is 256 MiB on this machine, the UMA carve-out 6 GiB.
static constexpr uint64_t kVisTotal = 256ull << 20;
static constexpr uint64_t kHiTotal = 1536ull << 20;
static constexpr uint64_t kGttCap = 512ull << 20;
static constexpr uint64_t kGttMaxBo = 256ull << 20;
static constexpr uint64_t kHostCap = 4096ull << 20, kHostMaxBo = 1024ull << 20;   // host imports, per client
static constexpr uint64_t kVaMask = (1ull << 48) - 1;
static constexpr int kMaxMaps = 4096;

static bool vaCanonical(uint64_t va) {
    uint64_t top = va >> 47;
    return top == 0 || top == 0x1FFFF;
}

class IOAccelPhxNativeClient;

class PhxBringup : public IOService {
    OSDeclareDefaultStructors(PhxBringup)
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    bool beginAccess();
    void endAccess();
    bool isStopped() const { return __atomic_load_n(&stopped, __ATOMIC_ACQUIRE); }
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) override;

    bool claimSession();
    void releaseSession();
    IOReturn readRegs(uint32_t first, uint32_t count, uint32_t *out);
    IOReturn vramRead(uint32_t byteOff, uint32_t count, uint32_t *out);
    IOReturn writeReg(uint32_t reg, uint32_t value, uint32_t *readback);
    IOReturn vramWrite(uint32_t byteOff, uint32_t value);
    IOReturn doorbellWrite(uint64_t byteOff, uint64_t value);
    IOReturn sysMem(uint64_t op, uint64_t a, uint64_t b, uint64_t *out0, uint64_t *out1);
    IOReturn smuMessage(uint32_t msg, uint32_t arg, uint32_t *resp, uint32_t *argAfter);
    IOReturn pspRing(uint32_t op, uint64_t carveOffset, uint64_t out[4]);
    IOReturn pspSubmit(uint32_t cmdId, uint64_t out[4]);
    IOReturn fwStage(uint32_t dstOffset, const void *bytes, uint32_t len);
    IOReturn loadIpFw(uint32_t fwType, uint32_t fwBufOffset, uint32_t size, uint64_t out[4]);
    IOReturn pspCtl(uint32_t op, uint32_t arg, uint64_t out[4]);
    IOReturn pspRaw(uint32_t cmdId, const uint32_t words[6], uint64_t out[4]);
    bool debugEnabled() const { return debug; }
    // E8: GPU execution. The userspace bring-up maps MES queues (compute = 0, gfx = 1) and hands them over (adoptQueue);
    // user BOs are then mapped into the VMID 8 page table and SUBMIT writes INDIRECT_BUFFERs into the queue's ring.
    IOReturn adoptQueue(const uint64_t in[6]);
    IOReturn claimAccel();
    bool vmHealthy() const { return !__atomic_load_n(&vmFaulted, __ATOMIC_ACQUIRE); }
    bool gpuReady() const { return !gpuLost && (gq[0].ready || gq[1].ready); }
    // true from the first adopted queue on: with the GPU gone after that, work must fail instead of retiring at once
    bool gpuWasAdopted() const { return gpuAdopted; }
    // one GPUVM context (VMID 8..15) per client process: RADV instances allocate VAs independently
    uint32_t vmidAlloc();
    bool vmidFree(uint32_t vmid, uint64_t lastSeq);
    void deferClient(IOAccelPhxNativeClient *client);
    IOReturn vmMap(uint32_t vmid, uint64_t va, IOMemoryDescriptor *md, uint64_t off, uint64_t size);
    IOReturn vmUnmap(uint32_t vmid, uint64_t va, uint64_t size);
    IOReturn gpuSubmit(uint32_t vmid, bool gfx, const uint64_t *ibVa, const uint32_t *ibDw, uint32_t n, uint64_t *seq);
    uint64_t gpuRetired() const;
    const phx_topology *capturedTopology() const { return topology; }
    IOReturn setPowerState(unsigned long ordinal, IOService *whichDevice) override;
    IOReturn cyclePower();
    // Every client call runs between gateEnter() and gateLeave(). The gate is shut from the start of a sleep until the
    // wake has the GPU back, so that no process sees a GPU without power.
    bool gateEnter();
    void gateLeave();
    IOReturn fwSnap(uint32_t op, uint32_t a, uint32_t b, uint32_t c, const void *bytes, uint32_t len);
    IOReturn coldBoot(uint64_t out[2]);
    IOReturn setGfxOffEnabled(bool enable);
    IOReturn setCgPgEnabled(bool enable);
    IOReturn setIpCg(uint32_t want);
    IOReturn setFenceIrqEnabled(bool enable);
    void waitSleepUs(uint32_t us);
    bool waitForFenceIrq(uint64_t target, uint64_t remainingNs, uint64_t &retiredOut);

private:
    static bool isGcRegRange(uint32_t first, uint32_t count);
    void gfxOffDisallow();
    void gfxOffAllow();
    void gfxOffArmDrained();
    static void gfxOffIdleTick(thread_call_param_t self, thread_call_param_t);
    void gfxOffIdleWork();
    void rlcEnterSafeMode() const;
    void rlcExitSafeMode() const;
    uint32_t rreg(uint32_t reg) const;
    void wreg(uint32_t reg, uint32_t value) const;
    uint32_t smuPoll() const;
    bool pspWaitTos(uint32_t timeoutMs) const;
    IOReturn pspRunCmd(uint32_t cmdId, const uint32_t *unionWords, uint32_t nWords, uint64_t out[4]);
    void hdpFlush() const;
    void readFbLayout();
    void clearRing();
    IOReturn sysMemLocked(uint64_t op, uint64_t a, uint64_t b, uint64_t *out0, uint64_t *out1);

    IORWLock *lifecycleLock{nullptr};
    bool stopped{false};
    const phx_topology *topology{nullptr};
    bool isSleeping{false};
    // Power changes: the PM thread, debug.phx_pm_cycle and selectors 114/115, one at a time. Outermost lock (pmLock -> gpuLock -> ...).
    IOLock *pmLock{nullptr};
    bool fenceIrqOnWake{false};      // fence interrupts were on at sleep (gpuLock)
    uint32_t sleepDoorbellAper{0};   // kRegDoorbellAperEn at sleep
    uint64_t sleepRetired{0};        // gpuRetired() at sleep: the fences in VRAM mean nothing once the GPU is lost
    bool gpuAdopted{false}, gpuLost{false};
    bool sleepDrained{false};        // no call inside and no work left at sleep: nothing that a rebuild would lose
    int cgPgOnWake{0}, ipCgOnWake{0};
    IOLock *gateLock{nullptr};       // a leaf; lives as long as the object, as waiting calls hold nothing else
    bool gateShut{false};
    uint32_t gateUsers{0};
    bool shutGate(uint32_t timeoutMs);
    void openGate();
    bool drainQueues();
    // The firmware for a bring-up without user space (selector 114): the images one after the other in fwSnapBuf.
    // Changed under pmLock only.
    IOBufferMemoryDescriptor *fwSnapBuf{nullptr};
    PhxFwImage fwImages[kPhxFwImages]{};
    uint32_t fwImageAt[kPhxFwImages]{};
    uint32_t fwSnapCount{0}, fwSnapUsed{0}, fwSnapFlags{0};
    bool fwSnapReady{false}, coldBootTried{false};
    // What user space last asked the SMU for and it forgets without power: MmhubPgEn, AllowZstates and
    // the soft maxima of GFXCLK, FCLK and SOCCLK. Changed under smuLock.
    static constexpr uint32_t kSmuKept[5] = {0x30, 0x25, 0x1B, 0x1E, 0x1D};
    uint32_t smuKeptArg[5]{};
    bool smuKeptSet[5]{};
    struct BootIo;
    PhxBootStep bootGpu();
    bool rebuildGpu();
    bool hardwareUnmoved();
    void pmSleepLocked();
    void pmWakeLocked();
    bool gpuStateLost() const;
    IOPCIDevice *pci{nullptr};
    IOMemoryMap *mmio{nullptr};
    IOLock *smuLock{nullptr};
    // UMA carve-out ("VRAM"): GPU MC address range and the system physical address behind it.
    uint64_t fbMcBase{0}, fbSize{0}, fbPhys{0};
    // BAR0 framebuffer aperture: the CPU window into the first fbAperLen bytes of VRAM. It is an MMIO
    // region above system RAM (phys 0x8_2040_0000 here, 256 MiB), so CPU writes through it reach the
    // GPU's local memory and never the macOS heap. This is how the PSP ring is initialised.
    IOMemoryMap *fbAper{nullptr};
    IOMemoryMap *doorbellMap{nullptr}; // BAR2: doorbell aperture (2 MiB)
    IOBufferMemoryDescriptor *sysBuf{nullptr}; // debug: physically contiguous system memory for GPU VM experiments
    uint64_t fbAperPhys{0}, fbAperLen{0};
    // Bytes of VRAM the firmware console (GOP framebuffer, at offset 0) covers: rowBytes x height of the boot mode.
    // 0 when the platform gave no console. The PSP ring must sit above it or the bring-up scribbles over the panel.
    uint64_t bootFbBytes{0};
    // MMIO dword to write 0 to for an HDP flush (0 if the NBIO remap register was implausible).
    uint32_t hdpFlushDword{0};
    // PSP KM ring (debug selector 101): MC address once created, else 0. The GPCOM command + fence buffers
    // (selector 103) live just above the ring in VRAM; offsets are VRAM byte offsets, Mc the matching MC address.
    uint64_t ringMc{0}, ringOff{0};
    uint64_t cmdOff{0}, cmdMc{0}, fenceOff{0}, fenceMc{0};
    uint32_t fenceCounter{0};
    // Firmware bring-up regions (set when the ring is created): TMR the PSP copies firmware into, and fw_buf
    // where the CPU stages ucode for LOAD_IP_FW. Offsets are VRAM byte offsets, Mc the matching MC addresses.
    uint64_t tmrOff{0}, tmrMc{0}, tmrSize{0};
    uint64_t fwBufOff{0}, fwBufMc{0}, fwBufSize{0};
    bool tmrSetUp{false};
    // E8 state: the adopted queues (ring/wb/fence are VRAM byte offsets reached through BAR0) and the VMID 8
    // page-table pool (physically contiguous system memory; page 0 is the root). Sequence numbers are global across
    // the queues; each queue's fence holds the last sequence it finished, and fseq/fend keep its outstanding
    // submissions in order (sequence, ring position after it).
    using GpuQueue = PhxGpuQueue;
    GpuQueue gq[2]{};
    uint64_t gSeq{0};
    uint64_t queueFence(const GpuQueue &q) const;
    uint64_t gpuRetiredLocked() const;          // caller holds gpuLock (including vmBind)
    IOLock *gpuLock{nullptr};
    // One GPUVM context (page tables) per client, and the eight hardware VMIDs lent to contexts at submission time,
    // as amdgpu does: a fixed VMID per client capped Metal at eight processes, and with every app allowed Metal the
    // ninth got no device (2026-10-20). A context's handle is its index + 1.
    // A context's page tables, in physically contiguous 64 KiB chunks allocated as it maps (most contexts need one or
    // two): a single 4 MiB contiguous pool per context failed once memory was fragmented. Table i is page i % 16 of
    // chunk i / 16; table 0 is the root.
    static constexpr uint32_t kPtChunkBytes = 64u << 10, kPtChunkPages = kPtChunkBytes / 4096, kPtChunks = 64;
    struct VmCtx {
        IOBufferMemoryDescriptor *chunk[kPtChunks];
        uint64_t chunkPhys[kPtChunks];
        uint64_t phys;                    // the root table
        uint32_t pages, used;
        bool busy;
        uint32_t hw;                      // the hardware VMID pointed at these tables, 0 = none
    };
    static constexpr uint32_t kMaxCtx = 96;
    VmCtx vm[kMaxCtx]{};
    struct HwVmid {
        uint32_t ctx;                     // handle of the context it points at, 0 = free
        uint64_t lastSeq, lastUse;        // its newest submission; when it was last bound or used
        uint64_t binding;                 // survives free/rebind, even to the same context handle
    };
    HwVmid hwv[8]{};
    uint64_t hwTick{0};
    uint32_t vmBind(uint32_t handle);
    VmCtx *vmCtx(uint32_t handle) { return handle && handle <= kMaxCtx && vm[handle - 1].busy ? &vm[handle - 1] : nullptr; }
    uint64_t *ptTable(const VmCtx &c, uint64_t phys) const;
    uint64_t ptTablePhys(VmCtx &c, uint32_t i);
    uint64_t *vmPde0(VmCtx &c, uint64_t va, bool alloc);
    uint64_t *vmPte(VmCtx &c, uint64_t va, bool alloc);
    bool vmFlushTlb(uint32_t vmid);
    bool vmFaulted{false};
    void ringPut(GpuQueue &q, uint32_t idx, uint32_t value);
    thread_call_t hangCall{nullptr};
    volatile bool hangStop{false};
    bool hangArmed{false};
    bool hasPendingHangWorkLocked() const;
    void armHangLocked();
    static void hangTick(thread_call_param_t self, thread_call_param_t);
    void hangCheck();
    void reapClients();
    IOAccelPhxNativeClient *retiringClients{nullptr};
    void killWaves(uint32_t vmid, bool all);
    // Kernel-managed GFXOFF & GC 11.0.1 CGCG/CGLS/PG state (lock order: client->lock -> gpuLock -> gfxOffLock -> smuLock)
    IOLock *gfxOffLock{nullptr};
    IOLock *waitLock{nullptr};
    volatile uint32_t waitGen{0};
    IOWorkLoop *irqWorkLoop{nullptr};
    IOFilterInterruptEventSource *irqSrc{nullptr};
    int msiIndex{-1};
    uint32_t ihRptr{0};
    uint32_t ihRbCntlActive{0};
    bool irqCpSaved{false};
    uint32_t origMe1Pipe0Int{0};
    void ihDisableLocked();
    static bool ihFilter(OSObject *owner, IOFilterInterruptEventSource *src);
    static void ihAction(OSObject *owner, IOInterruptEventSource *src, int count);
    thread_call_t gfxOffCall{nullptr};
    int32_t gfxOffRef{0};
    bool gfxOffAllowed{false};
    uint64_t gfxOffSince{0};   // mach_absolute_time() of the AllowGfxOff in force (gfxOffLock)
    // debug.phx_ip_cg (gpuLock): what the registers held before the first change, restored field by field
    bool ipCgSaved{false};
    uint32_t origAthub{0}, origHdpClk{0}, origHdpMem{0}, origIhClk{0}, origBifCpm{0}, origBifCntl2{0}, origBifTx{0};
    uint32_t smnRead(uint32_t addr) const;
    void smnWrite(uint32_t addr, uint32_t value) const;
    bool ipCgApply(uint32_t ip, bool on);
    void ipCgOffLocked();
    bool cgPgSaved{false};
    uint32_t origCgtt{0}, origCgcg{0}, origCgcg3d{0}, origPgCntl{0}, origPgDelay3{0};
    uint32_t origWptrPoll{0}, origCpInt{0}, origCpIntRing0{0}, origSdma0Cg{0};
    uint32_t origMecDbLow{0}, origMecDbHigh{0}, origCpDevId{0}, origMmAtcCg{0};
    bool debug{false};
    bool smuUsed{false};
    volatile SInt32 sessionOpen{0};
};

OSDefineMetaClassAndStructors(PhxBringup, IOService)

class IOAccelPhxNativeClient : public IOUserClient {
    OSDeclareDefaultStructors(IOAccelPhxNativeClient)
public:
    bool initWithTask(task_t owningTask, void *securityID, UInt32 type) override;
    bool start(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) override;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override;

private:
    friend class PhxBringup;
    IOAccelPhxNativeClient *retiringNext{nullptr};
    bool closing{false};
    bool releaseResources();
    struct Bo {
        IOMemoryDescriptor *md;   // an IOBufferMemoryDescriptor, or the caller's own pages (host, prepared)
        uint64_t size;
        uint32_t domain;
        uint32_t bits;
        uint8_t *kva;             // the kernel's view of the BO; NULL for host imports, which the kernel never reads
        bool host;
    };
    struct Map {
        bool used;
        uint32_t handle;
        uint64_t va, size, off;
        uint32_t flags;
    };
    struct DeferredUnmap {
        DeferredUnmap *next;
        uint64_t retireSeq;
        uint64_t va, size;
    };
    struct DeferredBo {
        DeferredBo *next;
        uint64_t retireSeq;
        Bo bo;
    };
    static constexpr uint32_t kMaxDeferredBos = 256;
    static constexpr uint32_t kMaxDeferredUnmaps = 512;

    IOReturn dispatchMethod(uint32_t selector, IOExternalMethodArguments *a);
    IOReturn doHello(IOExternalMethodArguments *a);
    IOReturn doQueryInfo(IOExternalMethodArguments *a);
    IOReturn doTopology(IOExternalMethodArguments *a);
    IOReturn doReadRegs(IOExternalMethodArguments *a);
    IOReturn doBoCreate(IOExternalMethodArguments *a);
    IOReturn doBoFree(IOExternalMethodArguments *a);
    IOReturn doBoImportHost(IOExternalMethodArguments *a);
    void boRelease(Bo &b);
    IOReturn doGemVa(IOExternalMethodArguments *a);
    IOReturn doCtx(IOExternalMethodArguments *a);
    IOReturn doSubmit(IOExternalMethodArguments *a);
    IOReturn doWaitSeq(IOExternalMethodArguments *a);
    IOReturn doSurfGpuMark(IOExternalMethodArguments *a);
    IOReturn doDbgSmu(IOExternalMethodArguments *a);
    IOReturn doDbgPspRing(IOExternalMethodArguments *a);
    IOReturn doDbgVramRead(IOExternalMethodArguments *a);
    IOReturn doDbgPspSubmit(IOExternalMethodArguments *a);
    IOReturn doDbgFwStage(IOExternalMethodArguments *a);
    IOReturn doDbgLoadIpFw(IOExternalMethodArguments *a);
    IOReturn doDbgPspCtl(IOExternalMethodArguments *a);
    IOReturn doDbgPspRaw(IOExternalMethodArguments *a);
    IOReturn doDbgWriteReg(IOExternalMethodArguments *a);
    IOReturn doDbgVramWrite(IOExternalMethodArguments *a);
    IOReturn doDbgDoorbell(IOExternalMethodArguments *a);
    IOReturn doDbgSysMem(IOExternalMethodArguments *a);
    IOReturn doDbgAdoptQueue(IOExternalMethodArguments *a);
    IOReturn doDbgClaim(IOExternalMethodArguments *a);
    IOReturn doDbgFwSnap(IOExternalMethodArguments *a);
    IOReturn doDbgGpuBoot(IOExternalMethodArguments *a);
    void flushBos();
    Bo *findBo(uint32_t h);
    bool ibCovered(uint64_t vaCanon, uint64_t bytes);
    void freeAll();
    bool waitForSeq(uint64_t target);
    bool waitIdle();
    bool drainDeferred(uint64_t retired);
    void dropDeferredAll();

    PhxBringup *owner{nullptr};
    IOLock *lock{nullptr};
    bool privileged{false};
    bool hello{false};
    bool sessionClaimed{false};
    uint32_t vmid{0};        // this client's GPUVM context, taken on its first GPU mapping or submission
    uint64_t lastSeq{0};     // its newest submission: the context is released only once the GPU is past it
    bool ensureVmid() { return vmid || (vmid = owner->vmidAlloc()) != 0; }
    Bo *bos{nullptr};      // PHXN_MAX_BOS entries, index = handle
    Map *maps{nullptr};    // kMaxMaps entries
    bool ctx[PHXN_MAX_CTX + 1]{};
    uint64_t visUsed{0}, hiUsed{0}, gttUsed{0}, hostUsed{0};
    task_t task{nullptr};
    uint64_t emitted{0};
    int lastIbMap{-1};
    DeferredUnmap *defUnmapsHead{nullptr}, *defUnmapsTail{nullptr};
    DeferredBo *defBosHead{nullptr}, *defBosTail{nullptr};
    uint32_t defUnmapCount{0}, defBoCount{0};
    PhxPendingFences pendingFences;
    void retireFences(uint64_t retired, bool publish = true);
};

OSDefineMetaClassAndStructors(IOAccelPhxNativeClient, IOUserClient)

// ---- service ---------------------------------------------------------------------------------------------

bool PhxBringup::start(IOService *provider) {
    int dummy = 0;
    if (PE_parse_boot_argn("-phxbringupoff", &dummy, sizeof(dummy)))
        return false;
    if (!IOService::start(provider))
        return false;
    lifecycleLock = IORWLockAlloc();
    gateLock = IOLockAlloc();
    if (!lifecycleLock || !gateLock)
        return false;
    pci = OSDynamicCast(IOPCIDevice, provider);
    if (!pci)
        return false;
    pci->retain();
    {
        uint16_t v = pci->configRead16(0);
        uint16_t d = pci->configRead16(2);
        uint8_t rev = pci->configRead8(8);
        uint16_t sv = pci->configRead16(0x2c);
        uint16_t sd = pci->configRead16(0x2e);
        topology = phx_find_topology(v, d, rev, sv, sd);
        if (topology) {
            setProperty("phx-topology-cu", topology->cu_active_number, 32);
            setProperty("phx-topology-rb", topology->num_rb_pipes, 32);
            IOLog("PhxBringup: topology matched: %u active CUs, %u RBs for device 0x%04x:0x%04x\n",
                  topology->cu_active_number, topology->num_rb_pipes, v, d);
        }
    }
    {   // the GPU must be a bus master before it can DMA to/from system memory (page tables, user BOs)
        uint16_t cmd = pci->configRead16(kIOPCIConfigCommand);
        setProperty("phx-pci-cmd-before", cmd, 16);
        pci->setBusMasterEnable(true);
        pci->setMemoryEnable(true);
        setProperty("phx-pci-cmd-after", pci->configRead16(kIOPCIConfigCommand), 16);
    }
    mmio = pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
    fbAper = pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
    if (fbAper) {
        fbAperLen = fbAper->getLength();
        fbAperPhys = fbAper->getPhysicalAddress();
    }
    doorbellMap = pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress2);
    smuLock = IOLockAlloc();
    gpuLock = IOLockAlloc();
    gfxOffLock = IOLockAlloc();
    waitLock = IOLockAlloc();
    pmLock = IOLockAlloc();
    uint32_t dbg = 0;
    debug = PE_parse_boot_argn("phxdebug", &dbg, sizeof(dbg)) && dbg == 1;
    if (mmio) {
        readFbLayout();
        // HDP flush window: the NBIO remap register holds the BAR5 byte offset where writing 0 flushes the
        // host data path. Accept it only if it is a plausible dword offset inside our MMIO aperture.
        uint32_t remap = rreg(PHX_NBIO_REMAP_HDP_MEM_FLUSH_CNTL);
        if (remap && remap != 0xFFFFFFFFu && (remap & 3) == 0 && remap + 4 <= mmio->getLength())
            hdpFlushDword = remap >> 2;
        setProperty("phx-hdp-flush-dword", hdpFlushDword, 32);
    }
    setProperty("phx-build", PHX_KEXT_BUILD, 32);
    setProperty("phx-stage", "E3");
    setProperty("phx-debug", debug);
    setProperty("phx-fb-aper-phys", fbAperPhys, 64);
    setProperty("phx-fb-aper-len", fbAperLen, 64);
    for (int idx = 0; idx < 8; idx++) {
        int itype = 0;
        if (pci->getInterruptType(idx, &itype) != kIOReturnSuccess)
            break;
        if (itype & kIOInterruptTypePCIMessaged) {
            msiIndex = idx;
            break;
        }
    }
    setProperty("phx-msi-index", static_cast<uint64_t>(msiIndex >= 0 ? static_cast<uint32_t>(msiIndex) : 0xFFFFFFFFu), 32);
    {   // the boot console: 2560x1600 on the Firebat (16 MB), 3200x2000 on the Redmi Book Pro 15 2023 (25.6 MB)
        PE_Video v;
        bzero(&v, sizeof(v));
        IOPlatformExpert *pe = getPlatform();
        if (pe && pe->getConsoleInfo(&v) == kIOReturnSuccess && v.v_baseAddr && v.v_rowBytes && v.v_height &&
            v.v_rowBytes <= 65536 && v.v_height <= 16384)
            bootFbBytes = static_cast<uint64_t>(v.v_rowBytes) * v.v_height;
        setProperty("phx-bootfb-bytes", bootFbBytes, 64);
        setProperty("phx-bootfb-width", static_cast<uint64_t>(v.v_width), 32);
        setProperty("phx-bootfb-height", static_cast<uint64_t>(v.v_height), 32);
    }
    IOLog("PhxBringup: service up (mmio %s, bar0 %s %llu MiB, debug %d)\n", mmio ? "mapped" : "unmapped",
          fbAper ? "mapped" : "unmapped", (unsigned long long)(fbAperLen >> 20), debug);
    gPhxBringup = this;
    gfxOffCall = thread_call_allocate(gfxOffIdleTick, this);
    hangCall = thread_call_allocate(hangTick, this);
    // hangCall is armed on-demand from gpuSubmit() / deferClient() (0 idle wakeups).
    // Last, as setPowerState() may run before these calls return and uses the locks above. The nub adds the driver to the
    // power plane, so it is provider->joinPMtree(this): the other way round (b55302b) the PCI device became its own power
    // child and this driver was in no plane, never told of a sleep. makeUsable() keeps it, and so the PCI device, at
    // state 1 while the system is awake, display sleep included.
    static IOPMPowerState pmStates[2] = {
        { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        { 1, IOPMDeviceUsable, IOPMPowerOn, IOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 }
    };
    PMinit();
    provider->joinPMtree(this);
    registerPowerDriver(this, pmStates, 2);
    makeUsable();
    registerService();
    return true;
}

bool PhxBringup::beginAccess() {
    if (!lifecycleLock)
        return false;
    IORWLockRead(lifecycleLock);
    if (isStopped()) {
        IORWLockUnlock(lifecycleLock);
        return false;
    }
    return true;
}

void PhxBringup::endAccess() {
    IORWLockUnlock(lifecycleLock);
}

void PhxBringup::free() {
    if (lifecycleLock)
        IORWLockFree(lifecycleLock);
    if (gateLock)
        IOLockFree(gateLock);
    if (fwSnapBuf)
        fwSnapBuf->release();
    IOService::free();
}

void PhxBringup::stop(IOService *provider) {
    if (!lifecycleLock) {
        IOService::stop(provider);
        return;
    }
    // Waits for a setPowerState() in progress and allows no other: it uses the locks freed below. Before lifecycleLock,
    // which debug.phx_pm_cycle holds while it has pmLock.
    PMstop();
    IORWLockWrite(lifecycleLock);
    if (isStopped()) {
        IORWLockUnlock(lifecycleLock);
        return;
    }
    __atomic_store_n(&stopped, true, __ATOMIC_RELEASE);
    if (gPhxBringup == this)
        gPhxBringup = nullptr;
    openGate();   // whoever waits there finds the driver stopped
    __atomic_store_n(&gGfxOffEnable, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gFenceIrq, 0, __ATOMIC_RELEASE);
    if (waitLock) {
        IOLockLock(waitLock);
        __atomic_fetch_add(&waitGen, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(waitLock, waitLock, false);
        IOLockUnlock(waitLock);
    }
    if (gpuLock) {
        gfxOffDisallow();   // for good: ihDisableLocked() writes GC registers, and nothing lets the GPU sleep after this
        IOLockLock(gpuLock);
        ihDisableLocked();
        ipCgOffLocked();
        IOLockUnlock(gpuLock);
    }
    if (irqSrc) {
        irqSrc->disable();
        if (irqWorkLoop)
            irqWorkLoop->removeEventSource(irqSrc);
        irqSrc->release();
        irqSrc = nullptr;
    }
    if (irqWorkLoop) {
        irqWorkLoop->release();
        irqWorkLoop = nullptr;
    }
    if (gfxOffLock) {
        // Serialize with gfxOffIdleWork()/gfxOffAllow() checking isStopped() under gfxOffLock
        // so no thread can re-arm gfxOffCall after thread_call_cancel_wait() below.
        IOLockLock(gfxOffLock);
        IOLockUnlock(gfxOffLock);
    }
    // Existing entry points have left before the writer lock is granted.
    const bool quarantine = gq[0].ready || gq[1].ready || sysBuf;
    if (quarantine)
        retain(); // DMA cannot be proven stopped: keep service, maps, locks and page tables alive until reboot.
    if (gfxOffCall) {
        thread_call_cancel_wait(gfxOffCall);
        thread_call_free(gfxOffCall);
        gfxOffCall = nullptr;
    }
    if (hangCall) {
        hangStop = true;   // a tick running now does not arm the next one
        thread_call_cancel_wait(hangCall);
        thread_call_free(hangCall);
        hangCall = nullptr;
    }
    if (gSysctlUp) {
        sysctl_unregister_oid(&sysctl__debug_phxbos_flush);
        sysctl_unregister_oid(&sysctl__debug_phxbos_flush_bytes);
        sysctl_unregister_oid(&sysctl__debug_phx_hang_ms);
        sysctl_unregister_oid(&sysctl__debug_phx_hang_kills);
        sysctl_unregister_oid(&sysctl__debug_phx_hang_ticks);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_delay_ms);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_active);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_entries);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_exits);
        sysctl_unregister_oid(&sysctl__debug_phx_cgpg);
        sysctl_unregister_oid(&sysctl__debug_phx_ip_cg);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_drain_us);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_drain_arms);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_us);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_exit_us);
        sysctl_unregister_oid(&sysctl__debug_phx_gfxoff_exit_us_max);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_eop_lost);
        sysctl_unregister_oid(&sysctl__debug_phx_wait_spin_us);
        sysctl_unregister_oid(&sysctl__debug_phx_fence_irq);
        sysctl_unregister_oid(&sysctl__debug_phx_pm_cycle);
        sysctl_unregister_oid(&sysctl__debug_phx_pm_state);
        sysctl_unregister_oid(&sysctl__debug_phx_fw_snapshot);
        sysctl_unregister_oid(&sysctl__debug_phx_gpu_boot_step);
        sysctl_unregister_oid(&sysctl__debug_phx_gpu_boot_ms);
        sysctl_unregister_oid(&sysctl__debug_phx_gpu_rebuilds);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_state);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_count);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_wakeups);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_polls);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_overflows);
        sysctl_unregister_oid(&sysctl__debug_phx_irq_last_wptr);
        sysctl_unregister_oid(&sysctl__debug_phx_async_retire);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_huge);
        sysctl_unregister_oid(&sysctl__debug_phx_bo_async_freed);
        sysctl_unregister_oid(&sysctl__debug_phx_va_async_unmaps);
        sysctl_unregister_oid(&sysctl__debug_phx_bo_sync_waits);
        sysctl_unregister_oid(&sysctl__debug_phx_async_pending);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_map_pages);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_frag_pages);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_huge_2m);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_map_us);
        sysctl_unregister_oid(&sysctl__debug_phx_vm_map_us_total);
        gSysctlUp = 0;
    }
    if (quarantine) {
        IOLog("PhxBringup: stopped with DMA resources pinned; reboot required to unload safely\n");
        IORWLockUnlock(lifecycleLock);
        IOService::stop(provider);
        return;
    }
    clearRing();
    if (fbAper) {
        fbAper->release();
        fbAper = nullptr;
    }
    if (sysBuf) {
        sysBuf->release();
        sysBuf = nullptr;
    }
    gq[0].ready = gq[1].ready = false;
    for (VmCtx &c : vm) {
        for (IOBufferMemoryDescriptor *b : c.chunk)
            if (b)
                b->release();
        c = VmCtx{};
    }
    for (HwVmid &h : hwv)
        h = HwVmid{};
    if (gpuLock) {
        IOLockFree(gpuLock);
        gpuLock = nullptr;
    }
    if (doorbellMap) {
        doorbellMap->release();
        doorbellMap = nullptr;
    }
    if (mmio) {
        mmio->release();
        mmio = nullptr;
    }
    if (pci) {
        pci->release();
        pci = nullptr;
    }
    if (smuLock) {
        IOLockFree(smuLock);
        smuLock = nullptr;
    }
    if (gfxOffLock) {
        IOLockFree(gfxOffLock);
        gfxOffLock = nullptr;
    }
    if (waitLock) {
        IOLockFree(waitLock);
        waitLock = nullptr;
    }
    if (pmLock) {
        IOLockFree(pmLock);
        pmLock = nullptr;
    }
    IORWLockUnlock(lifecycleLock);
    IOService::stop(provider);
}

IOReturn PhxBringup::setPowerState(unsigned long ordinal, IOService *) {
    if (!pmLock || !gpuLock || !gfxOffLock)
        return IOPMAckImplied;
    IOLockLock(pmLock);
    if (ordinal == 0)
        pmSleepLocked();
    else
        pmWakeLocked();
    IOLockUnlock(pmLock);
    return IOPMAckImplied;
}

bool PhxBringup::gateEnter() {
    if (!gateLock)
        return false;
    IOLockLock(gateLock);
    while (gateShut && !isStopped())
        IOLockSleep(gateLock, &gateShut, THREAD_UNINT);   // bounded: every sleep ends in pmWakeLocked()
    gateUsers++;
    IOLockUnlock(gateLock);
    return true;
}

void PhxBringup::gateLeave() {
    IOLockLock(gateLock);
    if (--gateUsers == 0 && gateShut)
        IOLockWakeup(gateLock, &gateUsers, false);
    IOLockUnlock(gateLock);
}

// False if calls were still inside when the time was up; the gate is shut either way.
bool PhxBringup::shutGate(uint32_t timeoutMs) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    IOLockLock(gateLock);
    gateShut = true;
    int wr = THREAD_AWAKENED;
    while (gateUsers && wr == THREAD_AWAKENED)
        wr = IOLockSleepDeadline(gateLock, &gateUsers, deadline, THREAD_UNINT);
    const bool empty = gateUsers == 0;
    IOLockUnlock(gateLock);
    return empty;
}

void PhxBringup::openGate() {
    IOLockLock(gateLock);
    gateShut = false;
    IOLockWakeup(gateLock, &gateShut, false);
    IOLockUnlock(gateLock);
}

// Waits for the submitted work, with the gate shut: 2 s, then 1 s more with every running wave killed.
bool PhxBringup::drainQueues() {
    if (gpuLost)
        return false;
    for (int ms = 0; ms < 3000; ms++) {
        IOLockLock(gpuLock);
        const bool done = gpuRetiredLocked() >= gSeq;
        if (!done && ms == 2000)
            killWaves(0, true);
        IOLockUnlock(gpuLock);
        if (done)
            return true;
        IOSleep(1);
    }
    return false;
}

// Quiets the driver for a sleep: no client calls, queues empty, no interrupts, hang ticks or GFXOFF until pmWakeLocked().
// The GPU keeps its power in debug.phx_pm_cycle and in a sleep that is given up, and loses it in S4.
void PhxBringup::pmSleepLocked() {
    if (isSleeping)
        return;
    IOLog("PhxBringup: going to sleep\n");
    bool empty = shutGate(3000);
    const bool drained = drainQueues();
    if (!empty)   // calls that were waiting for a GPU that hung
        empty = shutGate(1000);
    // Held until the wake: ihDisableLocked() writes GC registers, and nothing may allow GFXOFF in between.
    gfxOffDisallow();
    IOLockLock(gpuLock);
    fenceIrqOnWake = __atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE) != 0;
    if (fenceIrqOnWake) {
        __atomic_store_n(&gFenceIrq, 0, __ATOMIC_RELEASE);
        ihDisableLocked();   // before isSleeping, which makes it leave the CP interrupt enables set
    }
    sleepRetired = gpuRetiredLocked();
    sleepDrained = empty && drained && sleepRetired >= gSeq;
    if (sleepDrained) {
        // Each context takes a hardware VMID again with its first submission, and frees need no TLB flush until then.
        for (VmCtx &c : vm)
            c.hw = 0;
        for (HwVmid &h : hwv) {
            h.ctx = 0;
            h.lastSeq = 0;
        }
    } else if (!gpuLost) {
        IOLog("PhxBringup: sleeping with GPU work unfinished: a power loss now is final\n");
    }
    cgPgOnWake = gCgPgState;
    ipCgOnWake = gIpCg;
    const uint32_t aper = mmio ? rreg(kRegDoorbellAperEn) : 0u;
    sleepDoorbellAper = aper == 0xFFFFFFFFu ? 0u : aper;
    isSleeping = true;
    if (hangCall && hangArmed) {
        thread_call_cancel(hangCall);
        hangArmed = false;
    }
    IOLockUnlock(gpuLock);
    if (waitLock) {   // waiters go over to polling
        IOLockLock(waitLock);
        __atomic_fetch_add(&waitGen, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(waitLock, waitLock, false);
        IOLockUnlock(waitLock);
    }
    gPmState = 0;
}

// Only a doorbell aperture that was open at sleep and is shut (or unreadable) now counts as a loss.
bool PhxBringup::gpuStateLost() const {
    if (gpuLost)
        return true;
    if (!mmio || !gpuAdopted || !(sleepDoorbellAper & 1u))
        return false;
    const uint32_t aper = rreg(kRegDoorbellAperEn);
    return aper == 0xFFFFFFFFu || !(aper & 1u);
}

void PhxBringup::pmWakeLocked() {
    if (!isSleeping)
        return;
    const bool cut = gpuStateLost();
    const bool rebuilt = cut && !gpuLost && rebuildGpu();
    const bool lost = cut && !rebuilt;
    IOLockLock(gpuLock);
    if (lost) {
        // The queues, firmware and GART are gone with the power: refuse all GPU work and leave GC registers alone, as
        // vmFlushTlb() does after a timeout. Memory the GPU could reach stays pinned until the reboot.
        gpuLost = true;
        __atomic_store_n(&vmFaulted, true, __ATOMIC_RELEASE);
        fenceIrqOnWake = false;
        gCgPgState = gIpCg = 0;
    }
    isSleeping = false;
    const bool irq = fenceIrqOnWake;
    fenceIrqOnWake = false;
    if (!lost && hasPendingHangWorkLocked())
        armHangLocked();
    IOLockUnlock(gpuLock);
    if (rebuilt) {   // as they were: power savings only, so a failure is no reason to give the GPU up
        gGpuRebuilds++;
        if (cgPgOnWake && setCgPgEnabled(true) != kIOReturnSuccess)
            IOLog("PhxBringup: clock gating did not come back after the wake\n");
        if (ipCgOnWake && setIpCg(static_cast<uint32_t>(ipCgOnWake)) != kIOReturnSuccess)
            IOLog("PhxBringup: IP clock gating did not come back after the wake\n");
        for (uint32_t i = 0; i < 5; i++) {
            uint32_t resp = 0, after = 0;
            if (smuKeptSet[i] && (smuMessage(kSmuKept[i], smuKeptArg[i], &resp, &after) != kIOReturnSuccess || resp != 1u))
                IOLog("PhxBringup: SMU message 0x%x was not accepted after the wake (0x%x)\n", kSmuKept[i], resp);
        }
    }
    if (irq) {
        const IOReturn r = setFenceIrqEnabled(true);
        if (r != kIOReturnSuccess)
            IOLog("PhxBringup: fence interrupts did not come back after the wake (0x%x), waits poll\n", static_cast<unsigned>(r));
    }
    gfxOffAllow();
    gPmState = lost ? -1 : 1;
    OSIncrementAtomic(&gPmCycles);
    IOLog("PhxBringup: awake%s\n", lost ? ", but the GPU lost its state: no GPU work until a reboot" :
          rebuilt ? ", the GPU had lost its power and was brought up again" : "");
    openGate();
}

// ---- bring-up without user space (PhxGpuBoot.h) -----------------------------------------------------------------
struct PhxBringup::BootIo {
    PhxBringup &d;
    bool dirty{false};   // VRAM written since the last flush
    // The scripts have a system call between any two accesses. Here a register or doorbell write could overtake the VRAM
    // writes before it in the host data path, and the engine it starts would read old memory.
    void settle() {
        if (dirty)
            d.hdpFlush();
        dirty = false;
    }
    uint32_t rd(uint32_t reg) { return d.rreg(reg); }
    void wr(uint32_t reg, uint32_t v) {   // read back, as writeReg() does for the scripts
        settle();
        d.wreg(reg, v);
        __asm__ __volatile__("mfence" ::: "memory");
        (void)d.rreg(reg);
    }
    uint32_t vr(uint64_t off) {
        uint32_t v = 0;
        return d.vramRead(static_cast<uint32_t>(off), 1, &v) == kIOReturnSuccess ? v : 0;
    }
    void vw(uint64_t off, uint32_t v) {
        d.vramWrite(static_cast<uint32_t>(off), v);
        dirty = true;
    }
    void bell(uint64_t byteOff, uint64_t v) {
        settle();
        d.doorbellWrite(byteOff, v);
    }
    void usleep(uint32_t us) {
        if (us >= 1000)
            IOSleep((us + 999) / 1000);
        else
            IODelay(us);
    }
    void pspDestroy() {
        uint64_t out[4] = {0, 0, 0, 0};
        d.pspRing(2, 0, out);
    }
    bool pspCreate(uint64_t vramOff) {
        uint64_t out[4] = {0, 0, 0, 0};
        return d.pspRing(1, vramOff, out) == kIOReturnSuccess;
    }
    bool stage(uint32_t image, uint32_t at) {
        const uint8_t *bytes = static_cast<const uint8_t *>(d.fwSnapBuf->getBytesNoCopy()) + d.fwImageAt[image];
        return d.fwStage(at, bytes, d.fwImages[image].size) == kIOReturnSuccess;
    }
    bool psp(uint32_t cmd, const uint32_t (&words)[6]) {
        uint64_t out[4] = {0, 0, 0, 0};
        const IOReturn r = d.pspRaw(cmd, words, out);
        if (r == kIOReturnSuccess && static_cast<uint32_t>(out[0]) == 0)
            return true;
        IOLog("PhxBringup: PSP command 0x%x failed: 0x%x, status 0x%08x\n", cmd, static_cast<unsigned>(r), static_cast<uint32_t>(out[0]));
        return false;
    }
    bool smu(uint32_t msg, uint32_t arg) {
        uint32_t resp = 0, after = 0;
        const IOReturn r = d.smuMessage(msg, arg, &resp, &after);
        if (r == kIOReturnSuccess && resp == 1u)
            return true;
        IOLog("PhxBringup: SMU message 0x%x failed: 0x%x, response 0x%x\n", msg, static_cast<unsigned>(r), resp);
        return false;
    }
    bool adopt(const uint64_t (&queue)[6]) { return d.adoptQueue(queue) == kIOReturnSuccess; }
};

// pmLock and a gfxOffDisallow() are held, and no client call can reach the GPU.
PhxBootStep PhxBringup::bootGpu() {
    BootIo io{*this};
    const uint64_t t0 = mach_absolute_time();
    PhxGpuBoot<BootIo> boot(io, PhxBootLayout{fbMcBase, fbPhys, fbSize, fbAperLen, bootFbBytes});
    const bool sdma = !(fwSnapFlags & PHX_BOOT_NO_SDMA);
    const PhxBootStep step = boot.run(fwImages, fwSnapCount, sdma);
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
    gGpuBootStep = static_cast<int>(step);
    gGpuBootMs = static_cast<int>(ns / 1000000ull);
    IOLog("PhxBringup: GPU bring-up %s at step %d after %d ms%s\n", step == PhxBootStep::Done ? "done" : "FAILED", gGpuBootStep,
          gGpuBootMs, step == PhxBootStep::Done && sdma && !boot.sdmaRunning() ? " (SDMA does not work, halted)" : "");
    return step;
}

// The addresses that page tables, mappings and the firmware's TMR were built on. The firmware sets them up again at every
// power-on, and nothing promises that it picks the same ones; with others the GPU would write into someone's memory.
bool PhxBringup::hardwareUnmoved() {
    auto bar = [this](uint8_t reg, bool wide) {
        const uint64_t low = pci->configRead32(reg) & ~0xFull;
        return wide ? low | static_cast<uint64_t>(pci->configRead32(static_cast<uint8_t>(reg + 4))) << 32 : low;
    };
    if (!mmio || !fbAper || !doorbellMap)
        return false;
    const uint64_t bar0 = bar(kIOPCIConfigBaseAddress0, true), bar2 = bar(kIOPCIConfigBaseAddress2, true),
                   bar5 = bar(kIOPCIConfigBaseAddress5, false);
    if (bar0 != fbAperPhys || bar2 != doorbellMap->getPhysicalAddress() || bar5 != mmio->getPhysicalAddress()) {
        IOLog("PhxBringup: the GPU's BARs moved: 0x%llx 0x%llx 0x%llx\n", static_cast<unsigned long long>(bar0),
              static_cast<unsigned long long>(bar2), static_cast<unsigned long long>(bar5));
        return false;
    }
    pci->setBusMasterEnable(true);
    pci->setMemoryEnable(true);
    const uint64_t base = static_cast<uint64_t>(rreg(PHX_MMMC_VM_FB_LOCATION_BASE) & 0x00FFFFFF) << 24;
    const uint64_t top = static_cast<uint64_t>(rreg(PHX_MMMC_VM_FB_LOCATION_TOP) & 0x00FFFFFF) << 24;
    const uint64_t phys = static_cast<uint64_t>(rreg(PHX_MMMC_VM_FB_OFFSET)) << 24;
    if (base != fbMcBase || top + (1ull << 24) != fbMcBase + fbSize || phys != fbPhys) {
        IOLog("PhxBringup: the carve-out moved: MC 0x%llx..0x%llx, system 0x%llx\n", static_cast<unsigned long long>(base),
              static_cast<unsigned long long>(top), static_cast<unsigned long long>(phys));
        return false;
    }
    const uint32_t remap = rreg(PHX_NBIO_REMAP_HDP_MEM_FLUSH_CNTL);
    return !hdpFlushDword || remap == hdpFlushDword << 2;
}

// After a power loss: clears what the driver remembers of the old hardware state, then brings the GPU up from memory.
// Page tables, buffers and gSeq are in system memory and still valid; adoptQueue() starts both queues at gSeq.
bool PhxBringup::rebuildGpu() {
    if (!sleepDrained || !fwSnapReady) {
        IOLog("PhxBringup: no rebuild: %s\n", fwSnapReady ? "GPU work was unfinished at sleep" : "no firmware in memory");
        return false;
    }
    if (!hardwareUnmoved())
        return false;
    IOLockLock(gpuLock);
    for (GpuQueue &q : gq)
        q.ready = false;
    cgPgSaved = ipCgSaved = irqCpSaved = false;
    gCgPgState = gIpCg = 0;
    IOLockUnlock(gpuLock);
    IOLockLock(smuLock);
    clearRing();
    smuUsed = false;   // nothing has been sent since the power came back: do not wait for an answer
    IOLockUnlock(smuLock);
    return bootGpu() == PhxBootStep::Done;
}

// Selector 114. TryLock: a sleep waits for the calls inside the gate while it holds pmLock.
IOReturn PhxBringup::fwSnap(uint32_t op, uint32_t a, uint32_t b, uint32_t c, const void *bytes, uint32_t len) {
    if (!pmLock || !IOLockTryLock(pmLock))
        return kIOReturnBusy;
    IOReturn r = kIOReturnBadArgument;
    const uint32_t total = fwSnapBuf ? static_cast<uint32_t>(fwSnapBuf->getLength()) : 0;
    const uint32_t end = fwSnapCount ? fwImageAt[fwSnapCount - 1] + fwImages[fwSnapCount - 1].size : 0;
    if (op == 1) {
        if (a && a <= PHX_FWSNAP_MAX) {
            fwSnapReady = false;
            gFwSnapshot = 0;
            fwSnapCount = fwSnapUsed = 0;
            if (fwSnapBuf)
                fwSnapBuf->release();
            fwSnapBuf = IOBufferMemoryDescriptor::withCapacity(a, kIODirectionOut);
            r = fwSnapBuf ? kIOReturnSuccess : kIOReturnNoMemory;
        }
    } else if (!fwSnapBuf || fwSnapReady) {
        r = kIOReturnNotReady;
    } else if (op == 2) {
        const bool toc = fwSnapCount == 0;
        if (fwSnapUsed == end && fwSnapCount < kPhxFwImages && toc == (a == kPhxFwToc) && (!toc || b == 0) && c && !((b | c) & 3) &&
            phxRangeFits(b, c, PHX_VRAM_FWBUF_SIZE) && phxRangeFits(fwSnapUsed, c, total)) {
            fwImages[fwSnapCount] = {a, b, c};
            fwImageAt[fwSnapCount++] = fwSnapUsed;
            r = kIOReturnSuccess;
        }
    } else if (op == 3) {
        if (bytes && len && phxRangeFits(fwSnapUsed, len, end)) {
            memcpy(static_cast<uint8_t *>(fwSnapBuf->getBytesNoCopy()) + fwSnapUsed, bytes, len);
            fwSnapUsed += len;
            r = kIOReturnSuccess;
        }
    } else if (op == 4) {
        if (fwSnapCount == kPhxFwImages && fwSnapUsed == end && end == total && !(a & ~PHX_BOOT_NO_SDMA)) {
            fwSnapFlags = a;
            fwSnapReady = true;
            gFwSnapshot = 1;
            IOLog("PhxBringup: %u bytes of GPU firmware kept for a bring-up without user space\n", total);
            r = kIOReturnSuccess;
        }
    }
    IOLockUnlock(pmLock);
    return r;
}

// Selector 115: the rebuild's code on a GPU that has had power only since this boot, in place of the boot scripts. Success
// means that it ran; out[0] says how far.
IOReturn PhxBringup::coldBoot(uint64_t out[2]) {
    out[0] = out[1] = 0;
    if (!pmLock || !gpuLock || !IOLockTryLock(pmLock))
        return kIOReturnBusy;
    IOReturn r = kIOReturnSuccess;
    if (!fwSnapReady || !mmio || !fbAper || !doorbellMap) {
        r = kIOReturnNotReady;
    } else if (coldBootTried || gpuAdopted || isSleeping || ringMc) {
        r = kIOReturnExclusiveAccess;   // once, and only on a GPU nobody has touched
    } else {
        coldBootTried = true;
        gfxOffDisallow();
        const PhxBootStep step = bootGpu();
        if (step != PhxBootStep::Done && gpuAdopted) {   // one queue without the other: use neither
            IOLockLock(gpuLock);
            sleepRetired = gSeq;
            gpuLost = true;
            __atomic_store_n(&vmFaulted, true, __ATOMIC_RELEASE);
            IOLockUnlock(gpuLock);
        }
        gfxOffAllow();
        out[0] = static_cast<uint64_t>(step);
        out[1] = static_cast<uint64_t>(gGpuBootMs);
    }
    IOLockUnlock(pmLock);
    return r;
}

// debug.phx_pm_cycle: display sleep never reaches setPowerState(), so this is how the two paths are tried without a
// system sleep. The GPU keeps its power; client calls wait at the gate between the two halves.
IOReturn PhxBringup::cyclePower() {
    if (!pmLock || !gpuLock || !gfxOffLock || !gpuReady())
        return kIOReturnNotReady;
    IOLockLock(pmLock);
    const bool busy = isSleeping;
    if (!busy) {
        pmSleepLocked();
        IOSleep(50);
        pmWakeLocked();
    }
    IOLockUnlock(pmLock);
    return busy ? kIOReturnBusy : kIOReturnSuccess;
}

// GC 11.0.1 / MMHUB MMIO ranges that require GFX awake (excludes NBIO < 0x1260, DCN 0x34C0..0x6FFF, MP0/MP1/SMUIO 0x16000..0x16FFF)
bool PhxBringup::isGcRegRange(uint32_t first, uint32_t count) {
    if (!count)
        return false;
    const uint64_t end = static_cast<uint64_t>(first) + count;
    const bool gcLow = first < 0x34C0u && end > 0x1260u;
    const bool gcHigh = first < 0x16000u && end > 0x7000u;
    const bool mmhub = first < 0x1C000u && end > 0x1A000u;
    return gcLow || gcHigh || mmhub;
}

void PhxBringup::rlcEnterSafeMode() const {
    wreg(kRegRlcSafeMode, 0x3u);
    for (int i = 0; i < 1000 && (rreg(kRegRlcSafeMode) & 1u); i++)
        IODelay(1);
}

void PhxBringup::rlcExitSafeMode() const {
    wreg(kRegRlcSafeMode, 0x1u);
}

void PhxBringup::gfxOffDisallow() {
    if (!gfxOffLock)
        return;
    IOLockLock(gfxOffLock);
    gfxOffRef++;
    if (gfxOffAllowed) {
        if (gfxOffCall)
            thread_call_cancel(gfxOffCall);
        uint32_t resp = 0, after = 0;
        const uint64_t t0 = mach_absolute_time();
        IOReturn r = smuMessage(PHX_PPSMC_DisallowGfxOff, 0, &resp, &after);
        if (r != kIOReturnSuccess || resp != 1u) {
            IODelay(200);
            resp = 0;
            after = 0;
            r = smuMessage(PHX_PPSMC_DisallowGfxOff, 0, &resp, &after);
        }
        if (r == kIOReturnSuccess && resp == 1u) {
            gfxOffAllowed = false;
            gGfxOffActive = 0;
            OSAddAtomic64(1, &gGfxOffExits);
            uint64_t offNs = 0, exitNs = 0;
            absolutetime_to_nanoseconds(t0 - gfxOffSince, &offNs);
            absolutetime_to_nanoseconds(mach_absolute_time() - t0, &exitNs);
            OSAddAtomic64(static_cast<SInt64>(offNs / 1000u), &gGfxOffUs);
            OSAddAtomic64(static_cast<SInt64>(exitNs / 1000u), &gGfxOffExitUs);
            if (exitNs / 1000u > static_cast<uint64_t>(gGfxOffExitUsMax))
                gGfxOffExitUsMax = static_cast<int>(exitNs / 1000u);
            if (__atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE) && mmio) {
                if ((rreg(kRegCpIntCntlRing0) & kCpEopIntMask) != kCpEopIntMask) {
                    OSAddAtomic64(1, &gIrqEopLost);
                    wreg(kRegCpIntCntl, rreg(kRegCpIntCntl) | kCpEopIntMask);
                    wreg(kRegCpIntCntlRing0, rreg(kRegCpIntCntlRing0) | kCpEopIntMask);
                    wreg(kRegCpMe1Pipe0IntCntl, rreg(kRegCpMe1Pipe0IntCntl) | kCpEopIntMask);
                }
            }
        } else {
            IOLog("PhxBringup: DisallowGfxOff failed after retry (r=0x%x resp=0x%x); keeping gfxOffAllowed=true\n",
                  static_cast<unsigned>(r), resp);
        }
    }
    IOLockUnlock(gfxOffLock);
}

void PhxBringup::gfxOffAllow() {
    if (!gfxOffLock)
        return;
    IOLockLock(gfxOffLock);
    if (gfxOffRef > 0)
        gfxOffRef--;
    if (gfxOffRef == 0 && gGfxOffEnable && !gfxOffAllowed && !isSleeping && !isStopped() && gpuReady() && gfxOffCall) {
        int delayMs = gGfxOffDelayMs;
        if (delayMs < 20)
            delayMs = 20;
        else if (delayMs > 5000)
            delayMs = 5000;
        uint64_t d = 0;
        clock_interval_to_deadline(static_cast<uint32_t>(delayMs), kMillisecondScale, &d);
        thread_call_enter_delayed(gfxOffCall, d);
    }
    IOLockUnlock(gfxOffLock);
}

// From the fence interrupt's work loop: once both queues are empty, GFXOFF need not wait out phx_gfxoff_delay_ms, which
// steady 30-60 Hz drawing restarts before it ever ends. Only moves the timer up: gfxOffIdleWork() checks everything again.
// It never waits for a lock, as the next fence wakeup comes from this thread; whoever holds one is submitting anyway.
void PhxBringup::gfxOffArmDrained() {
    int us = gGfxOffDrainUs;
    if (us <= 0 || !__atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) || !gpuLock || !gfxOffLock || !IOLockTryLock(gpuLock))
        return;
    const bool drained = !isSleeping && gpuReady() && gpuRetiredLocked() >= gSeq;
    IOLockUnlock(gpuLock);
    if (!drained || !IOLockTryLock(gfxOffLock))
        return;
    if (gfxOffRef == 0 && !gfxOffAllowed && __atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) && !isSleeping &&
        !isStopped() && gfxOffCall) {
        if (us < 500)
            us = 500;
        else if (us > 20000)
            us = 20000;
        uint64_t d = 0;
        clock_interval_to_deadline(static_cast<uint32_t>(us), kMicrosecondScale, &d);
        thread_call_enter_delayed(gfxOffCall, d);
        OSAddAtomic64(1, &gGfxOffDrainArms);
    }
    IOLockUnlock(gfxOffLock);
}

void PhxBringup::gfxOffIdleTick(thread_call_param_t self, thread_call_param_t) {
    PhxBringup *me = static_cast<PhxBringup *>(self);
    if (me)
        me->gfxOffIdleWork();
}

void PhxBringup::gfxOffIdleWork() {
    // Do NOT call beginAccess() here: stop() holds IORWLockWrite(lifecycleLock) while waiting in
    // thread_call_cancel_wait(gfxOffCall), so acquiring IORWLockRead(lifecycleLock) here would ABBA deadlock.
    // stop() sets stopped=true and drains gfxOffCall before freeing gpuLock/gfxOffLock/smuLock/mmio.
    if (isStopped() || !gpuLock || !gfxOffLock || !__atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) ||
        isSleeping || !gpuReady())
        return;
    // Lock hierarchy: gpuLock -> gfxOffLock -> smuLock (strict leaf)
    IOLockLock(gpuLock);
    if (isStopped() || !__atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) || isSleeping || !gpuReady()) {
        IOLockUnlock(gpuLock);
        return;
    }
    const bool queuesIdle = (gpuRetiredLocked() >= gSeq);
    if (!queuesIdle) {
        IOLockUnlock(gpuLock);
        IOLockLock(gfxOffLock);
        if (__atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) && !isSleeping && !isStopped() && gfxOffCall) {
            int delayMs = gGfxOffDelayMs;
            if (delayMs < 20)
                delayMs = 20;
            else if (delayMs > 5000)
                delayMs = 5000;
            uint64_t d = 0;
            clock_interval_to_deadline(static_cast<uint32_t>(delayMs), kMillisecondScale, &d);
            thread_call_enter_delayed(gfxOffCall, d);
        }
        IOLockUnlock(gfxOffLock);
        return;
    }
    IOLockLock(gfxOffLock);
    if (gfxOffRef == 0 && !gfxOffAllowed && __atomic_load_n(&gGfxOffEnable, __ATOMIC_ACQUIRE) &&
        !isSleeping && !isStopped()) {
        uint32_t resp = 0, after = 0;
        if (smuMessage(PHX_PPSMC_AllowGfxOff, 0, &resp, &after) == kIOReturnSuccess && resp == 1u) {
            gfxOffAllowed = true;
            gfxOffSince = mach_absolute_time();
            gGfxOffActive = 1;
            OSAddAtomic64(1, &gGfxOffEntries);
        } else {
            IOLog("PhxBringup: AllowGfxOff SMU resp=0x%x\n", resp);
        }
    }
    IOLockUnlock(gfxOffLock);
    IOLockUnlock(gpuLock);
}

IOReturn PhxBringup::setCgPgEnabled(bool enable) {
    if (!mmio || !gpuReady())
        return kIOReturnNotReady;
    gfxOffDisallow();
    IOLockLock(gpuLock);
    if (isSleeping) {   // the registers may have no power; the wake turns the gating on again
        IOLockUnlock(gpuLock);
        gfxOffAllow();
        return kIOReturnNotReady;
    }
    rlcEnterSafeMode();
    if (enable) {
        if (!cgPgSaved) {
            origCgtt = rreg(kRegRlcCgttMgcgOverride);
            origCgcg = rreg(kRegRlcCgcgCglsCtrl);
            origCgcg3d = rreg(kRegRlcCgcgCglsCtrl3d);
            origPgCntl = rreg(kRegRlcPgCntl);
            origPgDelay3 = rreg(kRegRlcPgDelay3);
            origWptrPoll = rreg(kRegCpRbWptrPollCntl);
            origCpInt = rreg(kRegCpIntCntl);
            origCpIntRing0 = rreg(kRegCpIntCntlRing0);
            origSdma0Cg = rreg(kRegSdma0RlcCgcgCtrl);
            origMecDbLow = rreg(kRegCpMecDoorbellRangeLower);
            origMecDbHigh = rreg(kRegCpMecDoorbellRangeUpper);
            origCpDevId = rreg(kRegCpDeviceId);
            origMmAtcCg = rreg(kRegMmAtcL2MiscCg);
            cgPgSaved = true;
        }
        // Linux gfx_v11_0.c IP_VERSION(11,0,1): CGCG + CGLS + 3D CGCG/CGLS + MGCG + FGCG + Repeater + PerfClk + CGPG
        // plus disjoint MEC doorbell range [0..0x450], CP_DEVICE_ID=1, and MMHUB 3.0.1 MC MGCG + LS
        uint32_t cgtt = rreg(kRegRlcCgttMgcgOverride);
        cgtt &= ~0x000007BEu;
        wreg(kRegRlcCgttMgcgOverride, cgtt);

        uint32_t cgcg = rreg(kRegRlcCgcgCglsCtrl);
        cgcg &= ~0x07FFFFFCu;
        cgcg |= (0x36u << 8) | (0x0Fu << 2) | 0x3u;
        wreg(kRegRlcCgcgCglsCtrl, cgcg);

        uint32_t cgcg3d = rreg(kRegRlcCgcgCglsCtrl3d);
        cgcg3d &= ~0x07FFFFFCu;
        cgcg3d |= (0x36u << 8) | (0x0Fu << 2) | 0x3u;
        wreg(kRegRlcCgcgCglsCtrl3d, cgcg3d);

        wreg(kRegCpRbWptrPollCntl, 0x00900100u);
        wreg(kRegCpIntCntl, rreg(kRegCpIntCntl) | 0x003C0000u);
        wreg(kRegCpIntCntlRing0, rreg(kRegCpIntCntlRing0) | 0x003C0000u);
        wreg(kRegCpMecDoorbellRangeLower, 0x00000000u);
        wreg(kRegCpMecDoorbellRangeUpper, 0x00000450u);
        wreg(kRegCpDeviceId, 1u);
        wreg(kRegSdma0RlcCgcgCtrl, rreg(kRegSdma0RlcCgcgCtrl) | 0x2u);
        wreg(kRegMmAtcL2MiscCg, rreg(kRegMmAtcL2MiscCg) | 0x000C0000u);

        uint32_t pg = rreg(kRegRlcPgCntl);
        pg &= ~(1u << 23);
        pg |= 0x1u;
        wreg(kRegRlcPgCntl, pg);
        wreg(kRegRlcPgDelay3, 0x00001388u);
        gCgPgState = 1;
        IOLog("PhxBringup: GC 11.0.1 CGCG+CGLS+3D+MGCG+FGCG+CGPG+MMHUB enabled (cgtt=0x%08x cgcg=0x%08x pg=0x%08x mmhub=0x%08x)\n",
              rreg(kRegRlcCgttMgcgOverride), rreg(kRegRlcCgcgCglsCtrl), rreg(kRegRlcPgCntl), rreg(kRegMmAtcL2MiscCg));
    } else if (cgPgSaved) {
        wreg(kRegRlcPgCntl, origPgCntl);
        wreg(kRegRlcPgDelay3, origPgDelay3);
        wreg(kRegRlcCgcgCglsCtrl, origCgcg);
        wreg(kRegRlcCgcgCglsCtrl3d, origCgcg3d);
        wreg(kRegCpRbWptrPollCntl, origWptrPoll);
        const uint32_t eopKeep = __atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE) ? kCpEopIntMask : 0u;
        wreg(kRegCpIntCntl, origCpInt | eopKeep);
        wreg(kRegCpIntCntlRing0, origCpIntRing0 | eopKeep);
        wreg(kRegCpMecDoorbellRangeLower, origMecDbLow);
        wreg(kRegCpMecDoorbellRangeUpper, origMecDbHigh);
        wreg(kRegCpDeviceId, origCpDevId);
        wreg(kRegSdma0RlcCgcgCtrl, origSdma0Cg);
        wreg(kRegMmAtcL2MiscCg, origMmAtcCg);
        wreg(kRegRlcCgttMgcgOverride, origCgtt);
        gCgPgState = 0;
        IOLog("PhxBringup: GC 11.0.1 CGCG+CGLS+CGPG restored to pre-enable values\n");
    }
    rlcExitSafeMode();
    IOLockUnlock(gpuLock);
    gfxOffAllow();
    return kIOReturnSuccess;
}

// amdgpu_device_indirect_rreg/wreg. The index register is shared state: only under gpuLock.
uint32_t PhxBringup::smnRead(uint32_t addr) const {
    wreg(kRegPcieIndex2, addr);
    (void)rreg(kRegPcieIndex2);
    return rreg(kRegPcieData2);
}

void PhxBringup::smnWrite(uint32_t addr, uint32_t value) const {
    wreg(kRegPcieIndex2, addr);
    (void)rreg(kRegPcieIndex2);
    wreg(kRegPcieData2, value);
    (void)rreg(kRegPcieData2);
}

// One IP's gates on (Linux's sequence) or back to what they were. False if the registers did not take it; they then hold
// the old values again.
bool PhxBringup::ipCgApply(uint32_t ip, bool on) {
    // only the fields the gating owns are replaced: the rest is live status or belongs to someone else
    auto put = [](uint32_t now, uint32_t mask, uint32_t fields) { return (now & ~mask) | (fields & mask); };
    bool ok = true;
    if (ip == kIpCgAthub) {
        const uint32_t want = on ? kAthubCgMask : origAthub;
        wreg(kRegAthubMiscCntl, put(rreg(kRegAthubMiscCntl), kAthubCgMask, want));
        ok = ((rreg(kRegAthubMiscCntl) ^ want) & kAthubCgMask) == 0;
    } else if (ip == kIpCgHdp) {
        // hdp_v5_2: the memory clocks are forced on while the memory power mode changes, and that mode goes through off
        uint32_t clk = rreg(kRegHdpClkCntl) | kHdpMemClkOverrides;
        uint32_t mem = rreg(kRegHdpMemPowerCtrl) & ~kHdpMemPowerEnMask;
        const uint32_t wantMem = on ? kHdpMemLightSleep : origHdpMem, wantClk = on ? 0u : origHdpClk;
        wreg(kRegHdpClkCntl, clk);
        wreg(kRegHdpMemPowerCtrl, mem);
        if (wantMem & kHdpMemPowerEnMask) {
            mem = put(mem, kHdpMemPowerEnMask, wantMem);
            wreg(kRegHdpMemPowerCtrl, mem);
        }
        clk = put(clk, kHdpMemClkOverrides, wantClk);
        wreg(kRegHdpClkCntl, clk);
        clk = put(clk, kHdpClkOverrideMask, wantClk);
        wreg(kRegHdpClkCntl, clk);
        ok = ((rreg(kRegHdpClkCntl) ^ wantClk) & kHdpClkOverrideMask) == 0 &&
             ((rreg(kRegHdpMemPowerCtrl) ^ wantMem) & kHdpMemPowerEnMask) == 0;
    } else if (ip == kIpCgNbio) {
        const struct { uint32_t addr, mask, orig; } regs[3] = {{kSmnBifCpmControl, kBifCpmGateMask, origBifCpm},
                                                               {kSmnBifPcieCntl2, kBifSlvMemLs, origBifCntl2},
                                                               {kSmnBifTxPowerCtrl1, kBifTxMemLs, origBifTx}};
        for (const auto &g : regs) {
            const uint32_t want = on ? g.mask : g.orig;
            smnWrite(g.addr, put(smnRead(g.addr), g.mask, want));
            ok = ok && ((smnRead(g.addr) ^ want) & g.mask) == 0;
        }
    } else if (ip == kIpCgIh) {
        const uint32_t want = on ? 0u : origIhClk;
        wreg(kRegIhClkCtrl, put(rreg(kRegIhClkCtrl), kIhClkOverrideMask, want));
        ok = ((rreg(kRegIhClkCtrl) ^ want) & kIhClkOverrideMask) == 0;
    }
    if (!ok && on)
        ipCgApply(ip, false);
    return ok;
}

void PhxBringup::ipCgOffLocked() {
    if (!mmio || !ipCgSaved || !gpuReady())
        return;
    for (uint32_t ip = 1; ip <= kIpCgAll; ip <<= 1)
        if (static_cast<uint32_t>(gIpCg) & ip)
            ipCgApply(ip, false);
    gIpCg = 0;
}

// debug.phx_ip_cg. None of these registers is in GC, but with gpuLock and GFXOFF held off no submission, HDP flush or SMU
// transition of ours runs in the middle of a change.
IOReturn PhxBringup::setIpCg(uint32_t want) {
    if (want & ~kIpCgAll)
        return kIOReturnBadArgument;
    if (!mmio || !gpuLock || !gpuReady())
        return kIOReturnNotReady;
    IOReturn result = kIOReturnSuccess;
    gfxOffDisallow();
    IOLockLock(gpuLock);
    if (isSleeping) {
        result = kIOReturnNotReady;
    } else if (!ipCgSaved) {
        origAthub = rreg(kRegAthubMiscCntl);
        origHdpClk = rreg(kRegHdpClkCntl);
        origHdpMem = rreg(kRegHdpMemPowerCtrl);
        origIhClk = rreg(kRegIhClkCtrl);
        origBifCpm = smnRead(kSmnBifCpmControl);
        origBifCntl2 = smnRead(kSmnBifPcieCntl2);
        origBifTx = smnRead(kSmnBifTxPowerCtrl1);
        IOLog("PhxBringup: IP clock gating as found: athub 0x%08x hdp 0x%08x 0x%08x ih 0x%08x nbio 0x%08x 0x%08x 0x%08x\n",
              origAthub, origHdpClk, origHdpMem, origIhClk, origBifCpm, origBifCntl2, origBifTx);
        // Registers that are not there read all ones. ATHUB, HDP's delays and NBIO's latencies are never all zero either.
        bool there = origAthub && origHdpMem && origBifCpm;
        const uint32_t found[] = {origAthub, origHdpClk, origHdpMem, origIhClk, origBifCpm, origBifCntl2, origBifTx};
        for (const uint32_t v : found)
            there = there && v != 0xFFFFFFFFu;
        if (there)
            ipCgSaved = true;
        else
            result = kIOReturnUnsupported;
    }
    for (uint32_t ip = 1; result == kIOReturnSuccess && ip <= kIpCgAll; ip <<= 1) {
        const bool on = (want & ip) != 0;
        if (on == ((static_cast<uint32_t>(gIpCg) & ip) != 0))
            continue;
        if (ipCgApply(ip, on)) {
            gIpCg = on ? gIpCg | static_cast<int>(ip) : gIpCg & ~static_cast<int>(ip);
        } else {
            IOLog("PhxBringup: clock gating of IP %u did not take, left as found\n", ip);
            result = kIOReturnIOError;
        }
    }
    if (result == kIOReturnSuccess)
        IOLog("PhxBringup: IP clock gating mask 0x%x: athub 0x%08x hdp 0x%08x 0x%08x ih 0x%08x nbio 0x%08x 0x%08x 0x%08x\n",
              static_cast<unsigned>(gIpCg), rreg(kRegAthubMiscCntl), rreg(kRegHdpClkCntl), rreg(kRegHdpMemPowerCtrl),
              rreg(kRegIhClkCtrl), smnRead(kSmnBifCpmControl), smnRead(kSmnBifPcieCntl2), smnRead(kSmnBifTxPowerCtrl1));
    IOLockUnlock(gpuLock);
    gfxOffAllow();
    return result;
}

IOReturn PhxBringup::setGfxOffEnabled(bool enable) {
    if (!mmio || !gfxOffLock || !gpuReady())
        return kIOReturnNotReady;
    if (enable) {
        if (!gCgPgState)
            setCgPgEnabled(true);
        gGfxOffEnable = 1;
        gfxOffDisallow();
        gfxOffAllow();
        IOLog("PhxBringup: kernel-managed GFXOFF enabled (delay=%d ms)\n", gGfxOffDelayMs);
    } else {
        gGfxOffEnable = 0;
        if (gfxOffCall)
            thread_call_cancel(gfxOffCall);
        gfxOffDisallow();
        gfxOffAllow();
        IOLog("PhxBringup: kernel-managed GFXOFF disabled (GPU awake)\n");
    }
    return kIOReturnSuccess;
}

void PhxBringup::waitSleepUs(uint32_t us) {
    if (us == 0)
        return;
    if (!waitLock) {
        IOSleep(1);
        return;
    }
    if (us > 1000u)
        us = 1000u;
    uint64_t deadline = 0;
    clock_interval_to_deadline(us, kMicrosecondScale, &deadline);
    IOLockLock(waitLock);
    IOLockSleepDeadline(waitLock, waitLock, deadline, THREAD_UNINT);
    IOLockUnlock(waitLock);
}

bool PhxBringup::ihFilter(OSObject *owner, IOFilterInterruptEventSource *) {
    PhxBringup *me = static_cast<PhxBringup *>(owner);
    if (!me || me->isStopped() || !__atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE) || !me->fbAper || !me->mmio)
        return false;
    bool overflow = false;
    uint32_t wptr = *reinterpret_cast<const volatile uint32_t *>(me->fbAper->getVirtualAddress() + kIhWptrOff);
    if (wptr & 0x80000000u) {
        overflow = true;
        wptr = me->rreg(kRegIhRbWptr);
        const uint32_t cntl = me->rreg(kRegIhRbCntl);
        me->wreg(kRegIhRbCntl, cntl | 0x80000000u);
        me->wreg(kRegIhRbCntl, cntl & ~0x80000000u);
        OSAddAtomic64(1, &gIrqOverflows);
    }
    const uint32_t oldRptr = me->ihRptr;
    uint32_t wp = wptr & kIhRingMask;
    if (wp == oldRptr) {
        // Guard against PCIe MSI overtaking VRAM writeback: read MMIO WPTR directly once
        uint32_t mmWptr = me->rreg(kRegIhRbWptr);
        if (mmWptr & 0x80000000u) {
            overflow = true;
            const uint32_t cntl = me->rreg(kRegIhRbCntl);
            me->wreg(kRegIhRbCntl, cntl | 0x80000000u);
            me->wreg(kRegIhRbCntl, cntl & ~0x80000000u);
            OSAddAtomic64(1, &gIrqOverflows);
        }
        wp = mmWptr & kIhRingMask;
    }
    me->ihRptr = wp;
    // RPTR_REARM=1 in IH_RB_CNTL: writing IH_RB_RPTR both consumes all IVs and re-arms MSI
    me->wreg(kRegIhRbRptr, wp);
    gIrqLastWptr = static_cast<int>(wp);
    OSAddAtomic64(1, &gIrqCount);
    return (wp != oldRptr) || overflow;
}

void PhxBringup::ihAction(OSObject *owner, IOInterruptEventSource *, int) {
    PhxBringup *me = static_cast<PhxBringup *>(owner);
    if (!me || me->isStopped() || !me->waitLock)
        return;
    IOLockLock(me->waitLock);
    __atomic_fetch_add(&me->waitGen, 1u, __ATOMIC_RELEASE);
    IOLockWakeup(me->waitLock, me->waitLock, false);
    IOLockUnlock(me->waitLock);
    me->gfxOffArmDrained();   // after the waiters
}

void PhxBringup::ihDisableLocked() {
    if (irqSrc)
        irqSrc->disable();
    if (mmio) {
        if (gpuReady() && !isSleeping) {
            rlcEnterSafeMode();
            wreg(kRegCpIntCntl, rreg(kRegCpIntCntl) & ~kCpEopIntMask);
            wreg(kRegCpIntCntlRing0, rreg(kRegCpIntCntlRing0) & ~kCpEopIntMask);
            if (irqCpSaved)
                wreg(kRegCpMe1Pipe0IntCntl, origMe1Pipe0Int);
            else
                wreg(kRegCpMe1Pipe0IntCntl, rreg(kRegCpMe1Pipe0IntCntl) & ~kCpEopIntMask);
            rlcExitSafeMode();
        }
        wreg(kRegIhRbCntl, rreg(kRegIhRbCntl) & ~0x00020001u); // ENABLE_INTR=0, RB_ENABLE=0
    }
    ihRbCntlActive = 0;
    gIrqState = 0;
}

IOReturn PhxBringup::setFenceIrqEnabled(bool enable) {
    if (!mmio || !fbAper || !gpuLock || !waitLock || !gpuReady()) {
        gIrqState = -1;
        return kIOReturnNotReady;
    }
    if (!enable) {
        __atomic_store_n(&gFenceIrq, 0, __ATOMIC_RELEASE);
        IOLockLock(waitLock);
        __atomic_fetch_add(&waitGen, 1u, __ATOMIC_RELEASE);
        IOLockWakeup(waitLock, waitLock, false);
        IOLockUnlock(waitLock);
        gfxOffDisallow();
        IOLockLock(gpuLock);
        fenceIrqOnWake = false;
        ihDisableLocked();
        IOLockUnlock(gpuLock);
        gfxOffAllow();
        IOLog("PhxBringup: IH v6.0 MSI fence interrupts disabled\n");
        return kIOReturnSuccess;
    }
    if (msiIndex < 0) {
        gIrqState = -2;
        return kIOReturnUnsupported;
    }
    if (!fbMcBase || fbSize < kIhWptrOff + 4096ull || fbAperLen < kIhWptrOff + 4096ull ||
        mmio->getLength() < 0x3100u * 4u) {
        gIrqState = -4;
        return kIOReturnNoSpace;
    }
    gfxOffDisallow();
    IOLockLock(gpuLock);
    if (isSleeping)
        fenceIrqOnWake = true;   // pmWakeLocked() turns them on
    if (isSleeping || __atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE)) {
        IOLockUnlock(gpuLock);
        gfxOffAllow();
        return kIOReturnSuccess;
    }
    if (!irqWorkLoop) {
        irqWorkLoop = IOWorkLoop::workLoop();
        if (!irqWorkLoop) {
            gIrqState = -3;
            IOLockUnlock(gpuLock);
            gfxOffAllow();
            return kIOReturnNoMemory;
        }
    }
    if (!irqSrc) {
        irqSrc = IOFilterInterruptEventSource::filterInterruptEventSource(this, ihAction, ihFilter, pci, msiIndex);
        if (!irqSrc || irqWorkLoop->addEventSource(irqSrc) != kIOReturnSuccess) {
            if (irqSrc) {
                irqSrc->release();
                irqSrc = nullptr;
            }
            gIrqState = -3;
            IOLockUnlock(gpuLock);
            gfxOffAllow();
            return kIOReturnError;
        }
        irqSrc->disable();
    }

    // Zero 64 KiB IH ring + 4 KiB WPTR writeback in VRAM via BAR0 and flush to DRAM
    volatile uint32_t *rb = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + kIhRingOff);
    for (uint32_t i = 0; i < kIhRingBytes / 4u; i++)
        rb[i] = 0u;
    volatile uint32_t *wb = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + kIhWptrOff);
    for (uint32_t i = 0; i < 16u; i++)
        wb[i] = 0u;
    __asm__ __volatile__("sfence" ::: "memory");
    (void)rb[0];
    hdpFlush();
    ihRptr = 0u;

    // Exact Linux ih_v6_0_irq_init + Phoenix regtrace L5431..L5462 (MC_SPACE=4 VRAM MC, direct MMIO RPTR)
    wreg(kRegIhRbCntl, rreg(kRegIhRbCntl) & ~0x00020001u); // disable RB + INTR first
    wreg(kRegIhRbRptr, 0u);
    wreg(kRegIhRbWptr, 0u);

    const uint64_t rbMc = fbMcBase + kIhRingOff;
    const uint64_t wbMc = fbMcBase + kIhWptrOff;
    wreg(kRegIhRbBase, static_cast<uint32_t>(rbMc >> 8));
    wreg(kRegIhRbBaseHi, static_cast<uint32_t>((rbMc >> 40) & 0xFFu));

    // MC_SPACE=4 | RPTR_REARM=1 | MC_SNOOP=1 | WPTR_OVERFLOW_ENABLE=1 | WPTR_WRITEBACK_ENABLE=1 | RB_SIZE=14 (64 KiB)
    const uint32_t cntl = (4u << 28) | (1u << 21) | (1u << 20) | (1u << 16) | (1u << 8) | (14u << 1);
    wreg(kRegIhRbCntl, cntl | 0x80000000u); // WPTR_OVERFLOW_CLEAR=1
    wreg(kRegIhRbWptrAddrLo, static_cast<uint32_t>(wbMc & 0xFFFFFFFFu));
    wreg(kRegIhRbWptrAddrHi, static_cast<uint32_t>((wbMc >> 32) & 0xFFFFu));
    wreg(kRegIhRbWptr, 0u);
    wreg(kRegIhRbRptr, 0u);
    wreg(kRegIhDoorbellRptr, 0u); // ENABLE=0: use direct MMIO IH_RB_RPTR
    wreg(kRegIhStormClientList, rreg(kRegIhStormClientList) | (1u << 18));
    wreg(kRegIhIntFloodCntl, rreg(kRegIhIntFloodCntl) | (1u << 3));
    wreg(kRegIhMsiStormCtrl, (rreg(kRegIhMsiStormCtrl) & ~0x7u) | 3u);
    wreg(kRegIhRbCntlRing1, 0u); // the second ring stays off

    // ih_v6_0_toggle_ring_interrupts(true): RB_ENABLE -> CLEAR overflow -> ENABLE_INTR
    wreg(kRegIhRbCntl, cntl | 0x1u);
    wreg(kRegIhRbCntl, cntl | 0x1u | 0x80000000u);
    ihRbCntlActive = cntl | 0x00020001u;
    wreg(kRegIhRbCntl, ihRbCntlActive);

    // Enable GFX ME0 pipe0 + Compute ME1 pipe0 EOP fence interrupts
    rlcEnterSafeMode();
    if (!irqCpSaved) {
        origMe1Pipe0Int = rreg(kRegCpMe1Pipe0IntCntl);
        irqCpSaved = true;
    }
    wreg(kRegCpIntCntl, rreg(kRegCpIntCntl) | kCpEopIntMask);
    wreg(kRegCpIntCntlRing0, rreg(kRegCpIntCntlRing0) | kCpEopIntMask);
    wreg(kRegCpMe1Pipe0IntCntl, rreg(kRegCpMe1Pipe0IntCntl) | kCpEopIntMask);
    rlcExitSafeMode();

    __atomic_store_n(&gFenceIrq, 1, __ATOMIC_RELEASE);
    gIrqState = 1;
    irqSrc->enable();
    IOLockUnlock(gpuLock);
    gfxOffAllow();
    IOLog("PhxBringup: IH v6.0 MSI fence interrupts enabled (msi=%d rbMc=0x%llx wbMc=0x%llx cntl=0x%08x)\n",
          msiIndex, static_cast<unsigned long long>(rbMc), static_cast<unsigned long long>(wbMc), ihRbCntlActive);
    return kIOReturnSuccess;
}

bool PhxBringup::waitForFenceIrq(uint64_t target, uint64_t remainingNs, uint64_t &retiredOut) {
    if (!waitLock || !__atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE))
        return false;
    // Generation-counter protocol keeps waitLock a pure leaf lock (zero lock-order inversion, zero lost wakeup).
    const uint32_t gen = __atomic_load_n(&waitGen, __ATOMIC_ACQUIRE);
    retiredOut = gpuRetired();
    if (retiredOut >= target)
        return true;
    uint64_t sliceUs = remainingNs / 1000ull;
    if (sliceUs == 0)
        sliceUs = 1u;
    else if (sliceUs > 2000u)
        sliceUs = 2000u; // 2 ms safety cap so a missed MSI can never hang a wait
    uint64_t deadline = 0;
    clock_interval_to_deadline(static_cast<uint32_t>(sliceUs), kMicrosecondScale, &deadline);
    IOLockLock(waitLock);
    int wr = THREAD_AWAKENED;
    if (__atomic_load_n(&waitGen, __ATOMIC_ACQUIRE) == gen)
        wr = IOLockSleepDeadline(waitLock, waitLock, deadline, THREAD_UNINT);
    IOLockUnlock(waitLock);
    if (wr == THREAD_AWAKENED)
        OSAddAtomic64(1, &gIrqWakeups);
    else
        OSAddAtomic64(1, &gIrqPolls);
    retiredOut = gpuRetired();
    return true;
}

static int phx_fence_irq_sysctl SYSCTL_HANDLER_ARGS {
    int v = __atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE);
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    if (v != 0 && v != 1)
        return EINVAL;
    PhxBringup *me = gPhxBringup;
    if (!me || !me->beginAccess())
        return ENXIO;
    const IOReturn r = me->setFenceIrqEnabled(v != 0);
    me->endAccess();
    if (r == kIOReturnSuccess)
        return 0;
    if (r == kIOReturnUnsupported)
        return ENOTSUP;
    return EIO;
}

static int phx_pm_cycle_sysctl SYSCTL_HANDLER_ARGS {
    int v = gPmCycles;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    if (v != 1)
        return EINVAL;
    PhxBringup *me = gPhxBringup;
    if (!me || !me->beginAccess())
        return ENXIO;
    const IOReturn r = me->cyclePower();
    me->endAccess();
    return r == kIOReturnSuccess ? 0 : r == kIOReturnBusy ? EBUSY : EIO;
}

static int phx_gfxoff_sysctl SYSCTL_HANDLER_ARGS {
    int v = gGfxOffEnable;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    if (v != 0 && v != 1)
        return EINVAL;
    PhxBringup *me = gPhxBringup;
    if (!me || !me->beginAccess())
        return ENXIO;
    const IOReturn r = me->setGfxOffEnabled(v != 0);
    me->endAccess();
    return r == kIOReturnSuccess ? 0 : EIO;
}

static int phx_cgpg_sysctl SYSCTL_HANDLER_ARGS {
    int v = gCgPgState;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    if (v != 0 && v != 1)
        return EINVAL;
    PhxBringup *me = gPhxBringup;
    if (!me || !me->beginAccess())
        return ENXIO;
    const IOReturn r = me->setCgPgEnabled(v != 0);
    me->endAccess();
    return r == kIOReturnSuccess ? 0 : EIO;
}

static int phx_ip_cg_sysctl SYSCTL_HANDLER_ARGS {
    int v = gIpCg;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr)
        return err;
    PhxBringup *me = gPhxBringup;
    if (!me || !me->beginAccess())
        return ENXIO;
    const IOReturn r = me->setIpCg(static_cast<uint32_t>(v));
    me->endAccess();
    return r == kIOReturnSuccess ? 0 : r == kIOReturnBadArgument ? EINVAL : EIO;
}

uint32_t PhxBringup::rreg(uint32_t reg) const {
    return reinterpret_cast<volatile uint32_t *>(mmio->getVirtualAddress())[reg];
}

void PhxBringup::wreg(uint32_t reg, uint32_t value) const {
    reinterpret_cast<volatile uint32_t *>(mmio->getVirtualAddress())[reg] = value;
}

// FB location (MC, 16 MiB units, FB_BASE bits 23:0) and the system physical address of the carve-out (FB_OFFSET << 24).
void PhxBringup::readFbLayout() {
    uint32_t base = rreg(PHX_MMMC_VM_FB_LOCATION_BASE) & 0x00FFFFFF;
    uint32_t top = rreg(PHX_MMMC_VM_FB_LOCATION_TOP) & 0x00FFFFFF;
    fbMcBase = static_cast<uint64_t>(base) << 24;
    fbSize = top >= base ? (static_cast<uint64_t>(top - base) + 1) << 24 : 0;
    fbPhys = static_cast<uint64_t>(rreg(PHX_MMMC_VM_FB_OFFSET)) << 24;
    setProperty("phx-fb-mc-base", fbMcBase, 64);
    setProperty("phx-fb-size", fbSize, 64);
    setProperty("phx-fb-phys", fbPhys, 64);
    // About This Mac / System Information name the GPU from the PCI device's "model" and size its memory from
    // "VRAM,totalMB"; without them the 780M read "Display, 15 MB" (the boot framebuffer)
    static const char kModel780[] = "AMD Radeon 780M";
    static const char kModel760[] = "AMD Radeon 760M";
    static const char kModel740[] = "AMD Radeon 740M";
    const char *model = kModel780;
    unsigned modelSize = sizeof(kModel780);
    if (topology) {
        if (topology->cu_active_number <= 4) {
            model = kModel740; modelSize = sizeof(kModel740);
        } else if (topology->cu_active_number <= 8) {
            model = kModel760; modelSize = sizeof(kModel760);
        }
    }
    if (OSData *m = OSData::withBytes(model, modelSize)) {
        pci->setProperty("model", m);
        m->release();
    }
    if (fbSize)
        pci->setProperty("VRAM,totalMB", fbSize >> 20, 32);
}

void PhxBringup::clearRing() {
    ringMc = ringOff = 0;
    cmdOff = cmdMc = fenceOff = fenceMc = 0;
    fenceCounter = 0;
    tmrOff = tmrMc = tmrSize = 0;
    fwBufOff = fwBufMc = fwBufSize = 0;
    tmrSetUp = false;
}

// Drain the host data path so the PSP sees our VRAM writes before we ring the doorbell (C2PMSG_67).
void PhxBringup::hdpFlush() const {
    if (hdpFlushDword)
        wreg(hdpFlushDword, 0);
    (void)rreg(0x0DE3);   // read-back barrier (GRBM_STATUS), as in the reference
}

// Read-only: count dwords from VRAM at byteOff, through the BAR0 aperture. Used by debug selector 102 to
// find the live console framebuffer and a free (all-zero) VRAM region for the PSP structures.
IOReturn PhxBringup::vramRead(uint32_t byteOff, uint32_t count, uint32_t *out) {
    if (!fbAper)
        return kIOReturnNotReady;
    if ((byteOff & 3) || (static_cast<uint64_t>(byteOff) + static_cast<uint64_t>(count) * 4) > fbAperLen)
        return kIOReturnBadArgument;
    volatile uint32_t *v = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + byteOff);
    for (uint32_t i = 0; i < count; i++)
        out[i] = v[i];
    return kIOReturnSuccess;
}

// Write one MMIO dword (bring-up experimentation; root + phxdebug only). Returns the readback.
IOReturn PhxBringup::writeReg(uint32_t reg, uint32_t value, uint32_t *readback) {
    if (!mmio)
        return kIOReturnNotReady;
    if ((static_cast<uint64_t>(reg) + 1) * 4 > mmio->getLength())
        return kIOReturnBadArgument;
    const bool gc = isGcRegRange(reg, 1);
    if (gc)
        gfxOffDisallow();
    wreg(reg, value);
    __asm__ __volatile__("mfence" ::: "memory");
    *readback = rreg(reg);
    if (gc)
        gfxOffAllow();
    return kIOReturnSuccess;
}

// Debug DMA storage: one allocation per boot; the raw register path has no verified reset protocol.
IOReturn PhxBringup::sysMem(uint64_t op, uint64_t a, uint64_t b, uint64_t *out0, uint64_t *out1) {
    *out0 = *out1 = 0;
    if (!gpuLock)
        return kIOReturnNotReady;
    IOLockLock(gpuLock);
    const IOReturn result = sysMemLocked(op, a, b, out0, out1);
    IOLockUnlock(gpuLock);
    return result;
}

IOReturn PhxBringup::sysMemLocked(uint64_t op, uint64_t a, uint64_t b, uint64_t *out0, uint64_t *out1) {
    if (op < 1 || op > 4)
        return kIOReturnBadArgument;
    if (op == 1) {
        if (a == 0 || a > (64ull << 20))
            return kIOReturnBadArgument;
        // shortcut: retain exposed debug DMA pages until reboot; replacement needs a proven GPU reset protocol.
        if (sysBuf)
            return kIOReturnBusy;
        IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, a, 0x00007FFFFFFFF000ull);
        if (!buffer)
            return kIOReturnNoMemory;
        bzero(buffer->getBytesNoCopy(), a);
        sysBuf = buffer;
        *out0 = sysBuf->getPhysicalAddress();
        *out1 = sysBuf->getLength();
        return kIOReturnSuccess;
    }
    if (!sysBuf)
        return kIOReturnNotReady;
    if (op == 4)
        return kIOReturnBusy;
    if ((a & 3) || !phxRangeFits(a, 4, sysBuf->getLength()))
        return kIOReturnBadArgument;
    volatile uint32_t *p = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(sysBuf->getBytesNoCopy()) + a);
    if (op == 2) {
        __asm__ __volatile__("clflush (%0)\n\tmfence" ::"r"(p) : "memory");
        *out1 = *p;
        *out0 = sysBuf->getPhysicalAddress();
        return kIOReturnSuccess;
    }
    *p = static_cast<uint32_t>(b);
    __asm__ __volatile__("clflush (%0)\n\tmfence" ::"r"(p) : "memory");
    return kIOReturnSuccess;
}

// ---- E8: GPU execution ------------------------------------------------------------------------------------
// Everything here reproduces what tools/phxctl/mesboot.c proved on the 780M: VMID 8 with a 4-level table in
// system memory (PDE = next|VALID|SYSTEM|SNOOPED, no BFS/TF since gmc_v11 has translate_further off), system-page
// PTEs with MTYPE 4, invalidation on engine 17, and an ACQUIRE/RELEASE_MEM GL2 writeback after each IB.
static constexpr uint32_t kFirstUserVmid = 8, kNumUserVmids = 8;   // VMIDs 8..15, lent to client contexts (vmBind)
static constexpr uint64_t kPteSysFlags = 0x77ull | (4ull << 48);  // VALID SYSTEM SNOOPED EXEC READ WRITE, MTYPE 4
static constexpr uint64_t kPdePteBit = 1ull << 54;                // AMDGPU_PDE_PTE: treat PDB0 entry as 2 MiB leaf PTE
static constexpr uint64_t kPtAddrMask = 0x0000FFFFFFFFF000ull;
// GC registers (absolute dword index, GC base 0x1260): context n = context 0 + n (CNTL) / + 2n (address pairs),
// invalidation engine 17
static constexpr uint32_t kRegCtx0Cntl = 0x28E8, kRegCtx0BaseLo = 0x2953, kRegCtx0StartLo = 0x2973, kRegCtx0EndLo = 0x2993;
static constexpr uint32_t kRegInvEng17Req = 0x291C, kRegInvEng17Ack = 0x292E;

static inline void flushLine(const volatile void *p) {
    __asm__ __volatile__("clflush (%0)" ::"r"(p) : "memory");
}

uint64_t *PhxBringup::ptTable(const VmCtx &c, uint64_t phys) const {
    for (uint32_t i = 0; i < kPtChunks && c.chunk[i]; i++)
        if (phys - c.chunkPhys[i] < kPtChunkBytes)
            return reinterpret_cast<uint64_t *>(static_cast<uint8_t *>(c.chunk[i]->getBytesNoCopy()) + (phys - c.chunkPhys[i]));
    return nullptr;
}

// The physical address of table i, allocating (zeroed, flushed) the chunk it lives in; 0 when that fails.
uint64_t PhxBringup::ptTablePhys(VmCtx &c, uint32_t i) {
    const uint32_t k = i / kPtChunkPages;
    if (k >= kPtChunks)
        return 0;
    if (!c.chunk[k]) {
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous, kPtChunkBytes, kPtAddrMask);
        if (!b)
            return 0;
        uint8_t *p = static_cast<uint8_t *>(b->getBytesNoCopy());
        bzero(p, kPtChunkBytes);
        for (uint32_t o = 0; o < kPtChunkBytes; o += 64)
            flushLine(p + o);
        c.chunk[k] = b;
        c.chunkPhys[k] = b->getPhysicalAddress();
    }
    return c.chunkPhys[k] + static_cast<uint64_t>(i % kPtChunkPages) * 4096;
}

uint64_t *PhxBringup::vmPde0(VmCtx &c, uint64_t va, bool alloc) {
    uint64_t tbl = c.phys;
    for (int shift = 39; shift >= 30; shift -= 9) {
        uint64_t *t = ptTable(c, tbl);
        if (!t)
            return nullptr;
        uint64_t *e = t + ((va >> shift) & 511);
        if (!(*e & 1)) {
            if (!alloc || c.used >= c.pages)
                return nullptr;
            const uint64_t child = ptTablePhys(c, c.used);
            if (!child)
                return nullptr;
            c.used++;
            *e = child | 7;
            flushLine(e);
        }
        tbl = *e & kPtAddrMask;
    }
    uint64_t *t = ptTable(c, tbl);
    return t ? t + ((va >> 21) & 511) : nullptr;
}

uint64_t *PhxBringup::vmPte(VmCtx &c, uint64_t va, bool alloc) {
    uint64_t tbl = c.phys;
    for (int shift = 39; shift >= 21; shift -= 9) {
        uint64_t *t = ptTable(c, tbl);
        if (!t)
            return nullptr;
        uint64_t *e = t + ((va >> shift) & 511);
        if (!(*e & 1)) {
            if (!alloc || c.used >= c.pages)
                return nullptr;
            const uint64_t child = ptTablePhys(c, c.used);
            if (!child)
                return nullptr;
            c.used++;
            *e = child | 7;
            flushLine(e);
        } else if (shift == 21 && (*e & kPdePteBit)) {
            return nullptr; // already mapped as a 2 MiB huge-page leaf at PDB0
        }
        tbl = *e & kPtAddrMask;
    }
    uint64_t *t = ptTable(c, tbl);
    return t ? t + ((va >> 12) & 511) : nullptr;
}

bool PhxBringup::vmFlushTlb(uint32_t vmid) {
    __asm__ __volatile__("mfence" ::: "memory");
    wreg(kRegInvEng17Req, 0x00F80000u | (1u << vmid) | 1u);
    for (int i = 0; i < 1000; i++) {
        const uint32_t ack = rreg(kRegInvEng17Ack);
        if (ack != 0xFFFFFFFFu && (ack & (1u << vmid)))
            return true;
        IODelay(1);
    }
    __atomic_store_n(&vmFaulted, true, __ATOMIC_RELEASE);
    IOLog("PhxBringup: VMID %u TLB invalidation failed; retaining GPU resources until reboot\n", vmid);
    return false;
}

// Takes a free context: empty tables (root only), no hardware VMID until its first submission. Returns its handle,
// 0 when all kMaxCtx are in use.
uint32_t PhxBringup::vmidAlloc() {
    if (!gpuReady() || !vmHealthy())
        return 0;
    IOLockLock(gpuLock);
    for (uint32_t i = 0; i < kMaxCtx; i++) {
        VmCtx &c = vm[i];
        if (c.busy)
            continue;
        if (!c.chunk[0]) {
            c.phys = ptTablePhys(c, 0);
            if (!c.phys)
                break;
            c.pages = kPtChunks * kPtChunkPages;
        }
        c.used = 1;
        c.busy = true;
        c.hw = 0;
        IOLockUnlock(gpuLock);
        return i + 1;
    }
    IOLockUnlock(gpuLock);
    return 0;
}

// Points a hardware VMID at the context's tables for a submission (gpuLock held): the one it already has, a free one,
// or the least recently used one whose submissions the GPU has all finished (waits for one, bounded ~2 s). 0 on timeout.
uint32_t PhxBringup::vmBind(uint32_t handle) {
    VmCtx &c = vm[handle - 1];
    const uint64_t now = ++hwTick;
    if (c.hw) {
        hwv[c.hw - kFirstUserVmid].lastUse = now;
        return c.hw;
    }
    int pick = -1;
    for (int spin = 0; pick < 0; spin++) {
        const uint64_t done = gpuRetiredLocked();
        uint64_t oldest = ~0ull;
        for (uint32_t i = 0; i < kNumUserVmids; i++) {
            if (!hwv[i].ctx) {
                pick = static_cast<int>(i);
                break;
            }
            if (hwv[i].lastSeq <= done && hwv[i].lastUse < oldest) {
                oldest = hwv[i].lastUse;
                pick = static_cast<int>(i);
            }
        }
        if (pick >= 0)
            break;
        if (spin > 40000)
            return 0;
        IODelay(50);
    }
    HwVmid &h = hwv[pick];
    if (h.ctx)
        vm[h.ctx - 1].hw = 0;
    h.ctx = handle;
    h.binding++;
    h.lastSeq = 0;
    h.lastUse = now;
    const uint32_t vmid = kFirstUserVmid + static_cast<uint32_t>(pick);
    c.hw = vmid;
    wreg(kRegCtx0BaseLo + 2 * vmid, static_cast<uint32_t>(c.phys | 3));
    wreg(kRegCtx0BaseLo + 2 * vmid + 1, static_cast<uint32_t>(c.phys >> 32));
    wreg(kRegCtx0Cntl + vmid, 0x01fffe07);
    wreg(kRegCtx0StartLo + 2 * vmid, 0);
    wreg(kRegCtx0StartLo + 2 * vmid + 1, 0);
    wreg(kRegCtx0EndLo + 2 * vmid, 0xffffffff);
    wreg(kRegCtx0EndLo + 2 * vmid + 1, 0xf);
    if (!vmFlushTlb(vmid))
        return 0;
    return vmid;
}

// A timeout never licenses teardown: callers retain all resources until this succeeds.
bool PhxBringup::vmidFree(uint32_t handle, uint64_t lastSeq) {
    IOLockLock(gpuLock);
    if (isStopped() || !vmHealthy() || gpuRetiredLocked() < lastSeq) {
        IOLockUnlock(gpuLock);
        return false;
    }
    if (!vmCtx(handle)) {
        IOLockUnlock(gpuLock);
        return true;
    }
    VmCtx &c = vm[handle - 1];
    for (uint32_t k = 0; k < kPtChunks && c.chunk[k] && k * kPtChunkPages < c.used; k++) {
        const uint32_t n = c.used - k * kPtChunkPages < kPtChunkPages ? c.used - k * kPtChunkPages : kPtChunkPages;
        uint8_t *p = static_cast<uint8_t *>(c.chunk[k]->getBytesNoCopy());
        bzero(p, static_cast<size_t>(n) * 4096);
        for (uint32_t o = 0; o < n * 4096u; o += 64)
            flushLine(p + o);
    }
    if (c.hw) {
        gfxOffDisallow();
        const bool ok = vmFlushTlb(c.hw);
        gfxOffAllow();
        if (!ok) {
            IOLockUnlock(gpuLock);
            return false;
        }
        hwv[c.hw - kFirstUserVmid].ctx = 0;
        c.hw = 0;
    }
    c.used = 1;
    c.busy = false;
    IOLockUnlock(gpuLock);
    return true;
}

IOReturn PhxBringup::adoptQueue(const uint64_t in[6]) {
    if (!fbAper || !doorbellMap || !mmio || !fbMcBase || !gpuLock || !hangCall || !vmHealthy())
        return kIOReturnNotReady;
    // in[5] = fence offset | queue index (0 compute, 1 gfx): the fence is 8-byte aligned, so bit 0 is free
    const uint64_t ringOff = in[0], ringDw = in[1], wbOff = in[2], dbByte = in[3], wptr = in[4], fenceOff = in[5] & ~1ull;
    const uint32_t qi = static_cast<uint32_t>(in[5] & 1);
    if (ringDw < 256 || ringDw > 65536 || (ringDw & (ringDw - 1)) || (ringOff & 0xFF) ||
        !phxRangeFits(ringOff, ringDw * 4, fbAperLen) || (wbOff & 7) || !phxRangeFits(wbOff, 32, fbAperLen) || (fenceOff & 7) ||
        !phxRangeFits(fenceOff, 8, fbAperLen) || (dbByte & 7) || !phxRangeFits(dbByte, 8, doorbellMap->getLength()))
        return kIOReturnBadArgument;
    IOLockLock(gpuLock);
    GpuQueue &q = gq[qi];
    uint32_t oldest;
    if (q.ready && phxQueueOldest(q, queueFence(q), oldest)) {
        IOLockUnlock(gpuLock);
        return kIOReturnBusy;
    }
    bzero(&q, sizeof(q));
    q.gfx = qi == 1;
    q.ringOff = static_cast<uint32_t>(ringOff);
    q.ringDw = static_cast<uint32_t>(ringDw);
    q.wbOff = static_cast<uint32_t>(wbOff);
    q.fenceOff = static_cast<uint32_t>(fenceOff);
    q.dbByte = dbByte;
    q.wptr = q.doneEnd = wptr;
    volatile uint32_t *fence = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + fenceOff);
    fence[0] = static_cast<uint32_t>(gSeq);
    fence[1] = static_cast<uint32_t>(gSeq >> 32);
    hdpFlush();
    q.ready = true;
    gpuAdopted = true;
    IOLockUnlock(gpuLock);
    IOLog("PhxBringup: adopted %s queue ring=+0x%llx (%llu dw) wptr=%llu doorbell=+0x%llx\n",
          qi ? "gfx" : "compute", ringOff, ringDw, wptr, dbByte);
    return kIOReturnSuccess;
}

// PhxAccel (the NullMoth accelerator in its AMD configuration) starts only on a GPU marked as driven; matching is
// re-run so the accelerator personality, refused at boot, is offered the device again.
IOReturn PhxBringup::claimAccel() {
    if (!pci || !gpuReady())
        return kIOReturnNotReady;
    pci->setProperty("nmxgpu-claimed", kOSBooleanTrue);
    pci->registerService();
    IOLog("PhxBringup: GPU claimed for PhxAccel, matching re-run\n");
    return kIOReturnSuccess;
}

IOReturn PhxBringup::vmMap(uint32_t handle, uint64_t va, IOMemoryDescriptor *md, uint64_t off, uint64_t size) {
    if (!md || !size || ((va | off | size) & 4095) ||
        !phxRangeFits(off, size, md->getLength()) || !phxRangeFits(va, size, 1ull << 48))
        return kIOReturnBadArgument;
    const uint64_t t0 = mach_absolute_time();
    IOLockLock(gpuLock);
    if (!vmHealthy() || !vmCtx(handle)) {
        IOLockUnlock(gpuLock);
        return kIOReturnNotReady;
    }
    VmCtx &c = vm[handle - 1];
    const int hugeMode = __atomic_load_n(&gVmHuge, __ATOMIC_ACQUIRE);
    IOReturn r = kIOReturnSuccess;
    uint64_t mapped = 0;
    SInt64 fragPages = 0;
    SInt64 huge2m = 0;
    while (mapped < size) {
        IOByteCount segLen = 0;
        const addr64_t segPa = md->getPhysicalSegment(off + mapped, &segLen, kIOMemoryMapperNone);
        if (!segPa || (segPa & 4095) || segLen < 4096) {
            r = kIOReturnVMError;
            break;
        }
        uint64_t segBytes = segLen & ~4095ull;
        if (segBytes > size - mapped)
            segBytes = size - mapped;
        uint64_t segOff = 0;
        while (segOff < segBytes) {
            const uint64_t curVa = va + mapped;
            const uint64_t curPa = segPa + segOff;
            const uint64_t segRem = segBytes - segOff;
            // Optional 2 MiB PDB0 HugePage (AMDGPU_PDE_PTE | FRAG=9) when both VA and PA are 2 MiB aligned
            // and the PDB0 slot is currently empty (avoids allocating a 4 KiB PTB and populates L2+L1 TLB directly).
            if (hugeMode >= 2 && ((curVa | curPa) & 0x1FFFFFull) == 0 && segRem >= 0x200000ull) {
                uint64_t *pde0 = vmPde0(c, curVa, true);
                if (!pde0) {
                    r = kIOReturnNoMemory;
                    break;
                }
                if (!(*pde0 & 1)) {
                    *pde0 = (curPa & kPtAddrMask) | kPteSysFlags | kPdePteBit | (9ull << 7);
                    flushLine(pde0);
                    mapped += 0x200000ull;
                    segOff += 0x200000ull;
                    fragPages += 512;
                    huge2m++;
                    continue;
                }
            }
            const uint64_t ptRem = 0x200000ull - (curVa & 0x1FFFFFull);
            const uint64_t spanBytes = segRem < ptRem ? segRem : ptRem;
            const uint32_t spanPages = static_cast<uint32_t>(spanBytes >> 12);
            uint64_t *pte = vmPte(c, curVa, true);
            if (!pte) {
                r = kIOReturnNoMemory;
                break;
            }
            uint32_t p = 0;
            while (p < spanPages) {
                uint32_t frag = 0;
                uint32_t step = 1;
                if (hugeMode >= 1) {
                    const uint64_t pVa = curVa + static_cast<uint64_t>(p) * 4096ull;
                    const uint64_t pPa = curPa + static_cast<uint64_t>(p) * 4096ull;
                    const uint32_t remP = spanPages - p;
                    for (uint32_t f = 9; f >= 1; f--) {
                        const uint32_t needP = 1u << f;
                        if (needP <= remP && (((pVa | pPa) & ((4096ull << f) - 1ull)) == 0)) {
                            frag = f;
                            step = needP;
                            break;
                        }
                    }
                }
                const uint64_t flags = kPteSysFlags | (static_cast<uint64_t>(frag) << 7);
                for (uint32_t j = 0; j < step; j++) {
                    const uint32_t idx = p + j;
                    pte[idx] = ((curPa + static_cast<uint64_t>(idx) * 4096ull) & kPtAddrMask) | flags;
                    // Flush each 64-byte cache line once (at its last 8-byte slot or the end of the span).
                    if (((reinterpret_cast<uintptr_t>(pte + idx) & 63u) == 56u) || (idx + 1u == spanPages))
                        flushLine(pte + idx);
                }
                if (frag > 0) {
                    fragPages += step;
                    if (frag == 9)
                        huge2m++;
                }
                p += step;
            }
            mapped += spanBytes;
            segOff += spanBytes;
        }
        if (r != kIOReturnSuccess)
            break;
    }
    if (r != kIOReturnSuccess) {
        // The caller publishes no Map on failure, so no PTE/PDE from this attempt may survive.
        uint64_t p = 0;
        while (p < mapped) {
            const uint64_t curVa = va + p;
            const uint64_t rem = mapped - p;
            if ((curVa & 0x1FFFFFull) == 0 && rem >= 0x200000ull) {
                uint64_t *pde0 = vmPde0(c, curVa, false);
                if (pde0 && (*pde0 & kPdePteBit)) {
                    *pde0 = 0;
                    flushLine(pde0);
                    p += 0x200000ull;
                    continue;
                }
            }
            const uint64_t ptRem = 0x200000ull - (curVa & 0x1FFFFFull);
            const uint64_t spanBytes = rem < ptRem ? rem : ptRem;
            const uint32_t spanPages = static_cast<uint32_t>(spanBytes >> 12);
            uint64_t *pte = vmPte(c, curVa, false);
            if (pte) {
                for (uint32_t j = 0; j < spanPages; j++) {
                    pte[j] = 0;
                    if (((reinterpret_cast<uintptr_t>(pte + j) & 63u) == 56u) || (j + 1u == spanPages))
                        flushLine(pte + j);
                }
            }
            p += spanBytes;
        }
    } else {
        OSAddAtomic64(static_cast<SInt64>(mapped >> 12), &gVmMapPages);
        if (fragPages)
            OSAddAtomic64(fragPages, &gVmFragPages);
        if (huge2m)
            OSAddAtomic64(huge2m, &gVmHuge2m);
    }
    if (c.hw) {
        gfxOffDisallow();
        if (!vmFlushTlb(c.hw))
            r = kIOReturnTimeout;
        gfxOffAllow();
    }
    IOLockUnlock(gpuLock);
    uint64_t dtNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - t0, &dtNs);
    const SInt64 dtUs = static_cast<SInt64>(dtNs / 1000ull);
    gVmMapUsLast = dtUs;
    OSAddAtomic64(dtUs, &gVmMapUsTotal);
    return r;
}

IOReturn PhxBringup::vmUnmap(uint32_t handle, uint64_t va, uint64_t size) {
    IOLockLock(gpuLock);
    if (!vmHealthy() || !vmCtx(handle)) {
        IOLockUnlock(gpuLock);
        return kIOReturnNotReady;
    }
    VmCtx &c = vm[handle - 1];
    uint64_t p = 0;
    while (p < size) {
        const uint64_t curVa = va + p;
        const uint64_t rem = size - p;
        if ((curVa & 0x1FFFFFull) == 0 && rem >= 0x200000ull) {
            uint64_t *pde0 = vmPde0(c, curVa, false);
            if (pde0 && (*pde0 & kPdePteBit)) {
                *pde0 = 0;
                flushLine(pde0);
                p += 0x200000ull;
                continue;
            }
        }
        const uint64_t ptRem = 0x200000ull - (curVa & 0x1FFFFFull);
        const uint64_t spanBytes = rem < ptRem ? rem : ptRem;
        const uint32_t spanPages = static_cast<uint32_t>(spanBytes >> 12);
        uint64_t *pte = vmPte(c, curVa, false);
        if (pte) {
            for (uint32_t j = 0; j < spanPages; j++) {
                pte[j] = 0;
                if (((reinterpret_cast<uintptr_t>(pte + j) & 63u) == 56u) || (j + 1u == spanPages))
                    flushLine(pte + j);
            }
        }
        p += spanBytes;
    }
    bool flushed = true;
    if (c.hw) {
        gfxOffDisallow();
        flushed = vmFlushTlb(c.hw);
        gfxOffAllow();
    }
    IOLockUnlock(gpuLock);
    return flushed ? kIOReturnSuccess : kIOReturnTimeout;
}

void PhxBringup::ringPut(GpuQueue &q, uint32_t idx, uint32_t value) {
    const uint64_t slot = (q.wptr + idx) & (q.ringDw - 1);
    *reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + q.ringOff + slot * 4) = value;
}

uint64_t PhxBringup::queueFence(const GpuQueue &q) const {
    const volatile uint32_t *f = reinterpret_cast<const volatile uint32_t *>(fbAper->getVirtualAddress() + q.fenceOff);
    return static_cast<uint64_t>(f[0]) | (static_cast<uint64_t>(f[1]) << 32);
}

// Everything up to the returned sequence has finished: the oldest submission still running on any queue, minus one.
uint64_t PhxBringup::gpuRetired() const {
    IOLockLock(gpuLock);
    const uint64_t r = gpuRetiredLocked();
    IOLockUnlock(gpuLock);
    return r;
}

uint64_t PhxBringup::gpuRetiredLocked() const {
    if (gpuLost || isSleeping)
        return sleepRetired;
    uint64_t r = gSeq;
    for (const GpuQueue &q : gq) {
        if (!q.ready)
            continue;
        const uint64_t done = queueFence(q);
        uint32_t oldest;
        if (phxQueueOldest(q, done, oldest) && q.fseq[oldest] - 1 < r)
            r = q.fseq[oldest] - 1;
    }
    return r;
}

IOReturn PhxBringup::gpuSubmit(uint32_t handle, bool gfx, const uint64_t *ibVa, const uint32_t *ibDw, uint32_t n, uint64_t *seqOut) {
    if (!gpuLock)
        return kIOReturnNotReady;
    IOLockLock(gpuLock);
    // graphics IBs go to the gfx queue and compute IBs to the compute queue; with one of them missing, the other runs both
    GpuQueue *qp = gfx ? (gq[1].ready ? &gq[1] : &gq[0]) : (gq[0].ready ? &gq[0] : &gq[1]);
    if (!vmHealthy() || !qp->ready || !vmCtx(handle)) {
        IOLockUnlock(gpuLock);
        return kIOReturnNotReady;
    }
    GpuQueue &q = *qp;
    const uint32_t need = n * 4 + 8;
    if (need + 16 > q.ringDw) {
        IOLockUnlock(gpuLock);
        return kIOReturnBadArgument;
    }
    // Ring space and the 64-entry history: retire finished entries, wait for the oldest one if needed (bounded, ~2 s).
    for (int spin = 0;; spin++) {
        const uint64_t done = queueFence(q);
        while (q.head != q.tail && q.fseq[q.head & 63] <= done) {
            q.doneEnd = q.fend[q.head & 63];
            q.head++;
        }
        if (q.tail - q.head < 63 && q.wptr + need - q.doneEnd <= q.ringDw - 16)
            break;
        if (spin > 40000) {
            IOLockUnlock(gpuLock);
            return kIOReturnBusy;
        }
        IODelay(50);
    }
    // Ensure GFX is awake before vmBind / HDP flush / doorbell; zero SMU overhead while active
    gfxOffDisallow();
    const uint32_t vmid = vmBind(handle);
    if (!vmid) {
        const IOReturn result = vmHealthy() ? kIOReturnBusy : kIOReturnTimeout;
        gfxOffAllow();
        IOLockUnlock(gpuLock);
        return result;
    }
    uint32_t k = 0;
    for (uint32_t i = 0; i < n; i++) {
        ringPut(q, k++, 0xC0023F00);                               // INDIRECT_BUFFER
        // the CP wants the canonical (sign-extended) address: an upper-half IB (bit 47, where RADV puts them) with a
        // bare 16-bit high word silently wedges the queue
        const uint64_t cva = (ibVa[i] & (1ull << 47)) ? (ibVa[i] | 0xFFFF000000000000ull) : ibVa[i];
        ringPut(q, k++, static_cast<uint32_t>(cva) & ~3u);
        ringPut(q, k++, static_cast<uint32_t>(cva >> 32));
        // size | VMID, plus VALID on compute (gfx_v11_0_ring_emit_ib_compute; the gfx variant has no VALID bit)
        ringPut(q, k++, ibDw[i] | (q.gfx ? 0u : (1u << 23)) | (vmid << 24));
    }
    const uint64_t seq = ++gSeq;
    hwv[vmid - kFirstUserVmid].lastSeq = seq;
    const uint64_t fenceMc = fbMcBase + q.fenceOff;
    ringPut(q, k++, 0xC0064900);                                   // RELEASE_MEM, as gfx_v11_0_ring_emit_fence
    ringPut(q, k++, 0x06603514);                                   // GCR SEQ|GL2_WB|GLM_INV|GLM_WB, CP 3, CACHE_FLUSH_AND_INV_TS, idx 5
    // DATA_SEL 2 (64-bit); INT_SEL 2 (interrupt after write confirmed) when IH v6.0 fence IRQ is active
    ringPut(q, k++, __atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE) ? 0x42000000u : 0x40000000u);
    ringPut(q, k++, static_cast<uint32_t>(fenceMc));
    ringPut(q, k++, static_cast<uint32_t>(fenceMc >> 32));
    ringPut(q, k++, static_cast<uint32_t>(seq));
    ringPut(q, k++, static_cast<uint32_t>(seq >> 32));
    ringPut(q, k++, 0);
    q.wptr += k;
    q.fseq[q.tail & 63] = seq;
    q.fend[q.tail & 63] = q.wptr;
    q.fvmid[q.tail & 63] = vmid;
    q.fbinding[q.tail & 63] = hwv[vmid - kFirstUserVmid].binding;
    q.tail = q.tail + 1;
    // BAR0 is write-combined: drain the WC buffers so the packets are in VRAM before the CP is told about them
    __asm__ __volatile__("sfence" ::: "memory");
    (void)*reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + q.ringOff);
    hdpFlush();
    volatile uint32_t *wb = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + q.wbOff + 16);
    wb[0] = static_cast<uint32_t>(q.wptr);
    wb[1] = static_cast<uint32_t>(q.wptr >> 32);
    __asm__ __volatile__("sfence" ::: "memory");
    (void)wb[0];
    hdpFlush();
    __asm__ __volatile__("mfence" ::: "memory");
    *reinterpret_cast<volatile uint64_t *>(doorbellMap->getVirtualAddress() + q.dbByte) = q.wptr;
    gfxOffAllow();
    armHangLocked();
    IOLockUnlock(gpuLock);
    *seqOut = seq;
    return kIOReturnSuccess;
}

bool PhxBringup::hasPendingHangWorkLocked() const {
    if (gpuLost)
        return false;
    if (retiringClients != nullptr)
        return true;
    for (const GpuQueue &q : gq) {
        if (!q.ready)
            continue;
        uint32_t dummy = 0;
        if (phxQueueOldest(q, queueFence(q), dummy))
            return true;
    }
    return false;
}

void PhxBringup::armHangLocked() {
    if (hangArmed || hangStop || isSleeping || !hangCall)
        return;
    hangArmed = true;
    uint64_t d;
    clock_interval_to_deadline(500, kMillisecondScale, &d);
    thread_call_enter_delayed(hangCall, d);
}

// On-demand 500 ms watchdog: armed only while GPU queues have unfinished work or clients are retiring.
// When both queues and retiringClients are idle, stops re-arming (0 idle wakeups).
void PhxBringup::hangTick(thread_call_param_t self, thread_call_param_t) {
    PhxBringup *me = static_cast<PhxBringup *>(self);
    OSAddAtomic64(1, &gHangTicks);
    me->hangCheck();
    me->reapClients();
    if (!me->gpuLock)
        return;
    IOLockLock(me->gpuLock);
    me->hangArmed = false;
    if (!me->hangStop && !me->isSleeping && me->hangCall && me->hasPendingHangWorkLocked()) {
        me->hangArmed = true;
        uint64_t d;
        clock_interval_to_deadline(500, kMillisecondScale, &d);
        thread_call_enter_delayed(me->hangCall, d);
    }
    IOLockUnlock(me->gpuLock);
}

void PhxBringup::hangCheck() {
    const int limitMs = gHangMs;
    if (limitMs <= 0 || !mmio || !gpuLock || !gpuReady())
        return;
    uint64_t limit;
    nanoseconds_to_absolutetime(static_cast<uint64_t>(limitMs) * 1000000ull, &limit);
    IOLockLock(gpuLock);
    const uint64_t now = mach_absolute_time();
    for (GpuQueue &q : gq) {
        if (!q.ready)
            continue;
        const uint64_t done = queueFence(q);
        uint32_t oldest = 0;
        const PhxHangAction action = phxQueueHangAction(q, done, now, limit, oldest);
        if (action == PhxHangAction::None)
            continue;
        const uint32_t vmid = q.fvmid[oldest];
        if (vmid < kFirstUserVmid || vmid >= kFirstUserVmid + kNumUserVmids)
            continue;
        const HwVmid &h = hwv[vmid - kFirstUserVmid];
        // The GPU can finish during the check; VMID ownership cannot change until after killWaves.
        if (!phxQueueKillValid(q, oldest, queueFence(q), h.ctx, h.binding) ||
            h.ctx > kMaxCtx || !vm[h.ctx - 1].busy || vm[h.ctx - 1].hw != vmid)
            continue;
        if (action == PhxHangAction::Vmid) {
            killWaves(vmid, false);
            q.killedSeq = q.fseq[oldest];
            q.killedAll = false;
            q.lastProgress = now;
            IOLog("PhxBringup: %s queue stuck %d ms at seq %llu: killed the waves of VMID %u\n", q.gfx ? "gfx" : "compute",
                  limitMs, static_cast<unsigned long long>(q.fseq[oldest]), q.fvmid[oldest]);
        } else {
            killWaves(0, true);
            q.killedAll = true;
            IOLog("PhxBringup: %s queue still stuck at seq %llu: killed every wave\n", q.gfx ? "gfx" : "compute",
                  static_cast<unsigned long long>(q.fseq[oldest]));
        }
    }
    IOLockUnlock(gpuLock);
}

// gfx_v11_0_ring_soft_recovery: SQ_CMD kill (CMD 3) broadcast (MODE 1), limited to one VMID unless `all`, inside RLC
// safe mode
void PhxBringup::killWaves(uint32_t vmid, bool all) {
    gfxOffDisallow();
    rlcEnterSafeMode();
    wreg(kRegSqCmd, 0x13u | (all ? 0u : (0x80u | (vmid & 0xfu) << 28)));
    rlcExitSafeMode();
    gfxOffAllow();
    OSIncrementAtomic(&gHangKills);
}

IOReturn PhxBringup::doorbellWrite(uint64_t byteOff, uint64_t value) {
    if (!doorbellMap)
        return kIOReturnNotReady;
    if ((byteOff & 7) || !phxRangeFits(byteOff, 8, doorbellMap->getLength()))
        return kIOReturnBadArgument;
    *reinterpret_cast<volatile uint64_t *>(doorbellMap->getVirtualAddress() + byteOff) = value;
    return kIOReturnSuccess;
}

IOReturn PhxBringup::vramWrite(uint32_t byteOff, uint32_t value) {
    if (!fbAper)
        return kIOReturnNotReady;
    if ((byteOff & 3) || static_cast<uint64_t>(byteOff) + 4 > fbAperLen)
        return kIOReturnBadArgument;
    *reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + byteOff) = value;
    __asm__ __volatile__("sfence" ::: "memory");
    return kIOReturnSuccess;
}

// psp_wait_for(C2PMSG_64, MBOX_TOS_RESP_FLAG, MBOX_TOS_RESP_MASK): response flag set and status 0.
bool PhxBringup::pspWaitTos(uint32_t timeoutMs) const {
    for (uint32_t i = 0; i < timeoutMs * 10; i++) {
        if ((rreg(PHX_PSP_C2PMSG_64) & PHX_MBOX_TOS_MASK) == PHX_MBOX_TOS_READY)
            return true;
        IODelay(100);
    }
    return false;
}

// Debug selector 101: create / destroy the PSP 13.0.4 KM ring the way Linux psp_v13_0_ring_create / _stop and
// Cobalt64 psp_v14_0.cpp do. The ring lives in VRAM at carveOffset; the CPU writes it through the BAR0
// framebuffer aperture, which is MMIO above system RAM — so the PSP sees the bytes and the macOS heap is never
// touched. The MC address handed to the PSP is fbMcBase + carveOffset.
IOReturn PhxBringup::pspRing(uint32_t op, uint64_t carveOffset, uint64_t out[4]) {
    if (!mmio || !fbAper || !fbMcBase)
        return kIOReturnNotReady;
    IOReturn r = kIOReturnSuccess;
    IOLockLock(smuLock);
    if (op == 1) {
        if (ringMc) {
            r = kIOReturnExclusiveAccess;   // a ring is already live; destroy it first
        } else if ((carveOffset & 0xFFF) || carveOffset < bootFbBytes ||
                   !phxRangeFits(carveOffset, PHX_PSP_FENCE_REL + 0x1000, PHX_VRAM_RING_LIMIT) ||
                   PHX_VRAM_FWBUF_OFF + PHX_VRAM_FWBUF_SIZE > fbAperLen ||
                   (fbSize && PHX_VRAM_TMR_OFF + PHX_VRAM_TMR_MIN > fbSize)) {
            // ring+cmd+fence above the live console and below the scripts' structures; fw_buf must fit the aperture
            // and the TMR the UMA carve-out
            r = kIOReturnBadArgument;
            IOLog("PhxBringup: PSP ring at 0x%llx refused (console ends 0x%llx, BAR0 %llu MiB, VRAM %llu MiB)\n",
                  (unsigned long long)carveOffset, (unsigned long long)bootFbBytes,
                  (unsigned long long)(fbAperLen >> 20), (unsigned long long)(fbSize >> 20));
        } else {
            volatile uint32_t *ring = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + carveOffset);
            uint32_t nonzero = 0;
            for (uint32_t i = 0; i < PHX_PSP_RING_BUF_SIZE / 4; i++)
                nonzero |= ring[i];
            out[2] = nonzero == 0;           // report whether the VRAM region was already clear (informational)
            for (uint32_t i = 0; i < PHX_PSP_RING_BUF_SIZE / 4; i++)
                ring[i] = 0;                 // zero the ring buffer (Linux memsets ring_mem; safe via BAR0)
            if (!pspWaitTos(2000)) {
                r = kIOReturnNotReady;       // SOS not ready to accept the ring
            } else {
                ringMc = fbMcBase + carveOffset;
                wreg(PHX_PSP_C2PMSG_69, static_cast<uint32_t>(ringMc));
                wreg(PHX_PSP_C2PMSG_70, static_cast<uint32_t>(ringMc >> 32));
                wreg(PHX_PSP_C2PMSG_71, PHX_PSP_RING_SIZE);
                wreg(PHX_PSP_C2PMSG_64, PHX_PSP_RING_TYPE_KM << 16);
                IOSleep(20);
                if (!pspWaitTos(2000)) {
                    r = kIOReturnTimeout;    // raw C2PMSG_64 (with PSP status in bits 15:0) returned in out[0]
                    ringMc = 0;              // not established: allow destroy + retry
                } else {
                    // Ring is live. Lay the GPCOM command + fence buffers just above it and zero them,
                    // then reset the doorbell so wptr agrees with our slot 0 (Linux psp_v13_0_ring_create).
                    ringOff = carveOffset;
                    cmdOff = carveOffset + PHX_PSP_CMD_REL;
                    fenceOff = carveOffset + PHX_PSP_FENCE_REL;
                    cmdMc = fbMcBase + cmdOff;
                    fenceMc = fbMcBase + fenceOff;
                    fenceCounter = 0;
                    tmrOff = PHX_VRAM_TMR_OFF;
                    tmrMc = fbMcBase + tmrOff;
                    tmrSize = 0;
                    tmrSetUp = false;
                    fwBufOff = PHX_VRAM_FWBUF_OFF;
                    fwBufMc = fbMcBase + fwBufOff;
                    fwBufSize = PHX_VRAM_FWBUF_SIZE;
                    volatile uint32_t *cmd = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + cmdOff);
                    volatile uint32_t *fen = reinterpret_cast<volatile uint32_t *>(fbAper->getVirtualAddress() + fenceOff);
                    for (uint32_t i = 0; i < 0x1000 / 4; i++) {
                        cmd[i] = 0;
                        fen[i] = 0;
                    }
                    wreg(PHX_PSP_C2PMSG_67, 0);
                }
            }
        }
    } else if (op == 2) {
        wreg(PHX_PSP_C2PMSG_64, PHX_GFX_CTRL_CMD_ID_DESTROY_RINGS);
        IOSleep(20);
        if (!pspWaitTos(2000))
            r = kIOReturnTimeout;
        clearRing();
    } else if (op != 3) {
        r = kIOReturnBadArgument;
    }
    out[0] = rreg(PHX_PSP_C2PMSG_64);
    out[1] = ringMc;
    out[3] = rreg(PHX_PSP_C2PMSG_67);
    IOLockUnlock(smuLock);
    return r;
}

// Core GPCOM submit (caller holds smuLock and a ring exists): write a prepared command — cmd_id plus up to
// nWords union dwords at +28 — into the VRAM command buffer, ring the doorbell, wait for the PSP's fence and
// read the response. Ports Linux psp_cmd_submit_buf / Cobalt64 psp_ring_cmd_submit.
IOReturn PhxBringup::pspRunCmd(uint32_t cmdId, const uint32_t *unionWords, uint32_t nWords, uint64_t out[4]) {
    volatile uint8_t *base = reinterpret_cast<volatile uint8_t *>(fbAper->getVirtualAddress());
    volatile uint32_t *cmd = reinterpret_cast<volatile uint32_t *>(base + cmdOff);
    volatile uint32_t *fen = reinterpret_cast<volatile uint32_t *>(base + fenceOff);

    // Command buffer: zero it, set cmd_id (buf_size/buf_version stay 0, as upstream does), then the union.
    for (uint32_t i = 0; i < PHX_PSP_CMD_BUF_SIZE / 4; i++)
        cmd[i] = 0;
    cmd[PHX_PSP_CMD_HDR_CMD_ID_OFFSET / 4] = cmdId;
    for (uint32_t i = 0; i < nWords && i < 14; i++)
        cmd[PHX_PSP_GFX_CMD_UNION_OFFSET / 4 + i] = unionWords[i];

    uint32_t fence = ++fenceCounter;
    fen[0] = 0;

    // Ring frame at the slot the current wptr points to.
    uint32_t wptr = rreg(PHX_PSP_C2PMSG_67);
    const uint32_t ringSizeDw = PHX_PSP_RING_SIZE / 4;         // 1024
    const uint32_t frameSizeDw = PHX_PSP_GFX_FRAME_SIZE / 4;   // 16
    uint32_t slot = (wptr % ringSizeDw == 0) ? 0 : wptr / frameSizeDw;
    if (slot >= PHX_PSP_RING_SIZE / PHX_PSP_GFX_FRAME_SIZE)
        return kIOReturnInternalError;
    PhxGfxRbFrame frame;
    bzero(&frame, sizeof(frame));
    frame.cmd_buf_addr_lo = static_cast<uint32_t>(cmdMc);
    frame.cmd_buf_addr_hi = static_cast<uint32_t>(cmdMc >> 32);
    frame.fence_addr_lo = static_cast<uint32_t>(fenceMc);
    frame.fence_addr_hi = static_cast<uint32_t>(fenceMc >> 32);
    frame.fence_value = fence;
    volatile uint32_t *slotp =
        reinterpret_cast<volatile uint32_t *>(base + ringOff + static_cast<uint64_t>(slot) * PHX_PSP_GFX_FRAME_SIZE);
    const uint32_t *src = reinterpret_cast<const uint32_t *>(&frame);
    for (uint32_t i = 0; i < PHX_PSP_GFX_FRAME_SIZE / 4; i++)
        slotp[i] = src[i];

    // Drain CPU write buffers, flush the host data path, then ring the doorbell.
    __asm__ __volatile__("sfence" ::: "memory");
    hdpFlush();
    wptr = (wptr + frameSizeDw) % ringSizeDw;
    wreg(PHX_PSP_C2PMSG_67, wptr);

    // Wait for the PSP to write the fence value into VRAM (BAR0 read bypasses the CPU cache).
    uint32_t observed = 0, us = 0;
    const uint32_t budgetUs = 5000000;
    while (us < budgetUs) {
        observed = fen[0];
        if (observed == fence)
            break;
        IOSleep(1);
        us += 1000;
    }
    uint32_t status = cmd[PHX_PSP_GFX_RESP_OFFSET / 4];
    // Always succeed at the transport level so IOKit delivers the outputs; the PSP result is in out[].
    // out[1] = elapsed us (≈budget on a fence timeout), so userspace distinguishes timeout from a status code.
    out[0] = (observed == fence) ? status : 0xFFFFFFFFu;  // 0xFFFFFFFF = fence never arrived
    out[1] = us;
    out[2] = cmd[(PHX_PSP_GFX_RESP_OFFSET + 8) / 4];   // resp.fw_addr_lo / session_id
    out[3] = cmd[(PHX_PSP_GFX_RESP_OFFSET + 12) / 4];  // resp.fw_addr_hi
    return kIOReturnSuccess;
}

// Selector 103: no-payload query command (FB_FW_RESERV_ADDR/EXT only) — validates the ring without touching GPU power.
IOReturn PhxBringup::pspSubmit(uint32_t cmdId, uint64_t out[4]) {
    if (!mmio || !fbAper)
        return kIOReturnNotReady;
    if (cmdId != PHX_PSP_GFX_CMD_FB_FW_RESERV_ADDR && cmdId != PHX_PSP_GFX_CMD_FB_FW_RESERV_EXT_ADDR)
        return kIOReturnNotPermitted;
    IOLockLock(smuLock);
    IOReturn r = ringMc ? pspRunCmd(cmdId, nullptr, 0, out) : kIOReturnNotReady;
    IOLockUnlock(smuLock);
    return r;
}

// Selector 104: stage a chunk of firmware bytes into the VRAM fw_buf through BAR0 (no submit).
IOReturn PhxBringup::fwStage(uint32_t dstOffset, const void *bytes, uint32_t len) {
    if (!fbAper || !fwBufSize)
        return kIOReturnNotReady;
    if ((dstOffset & 3) || static_cast<uint64_t>(dstOffset) + len > fwBufSize)
        return kIOReturnBadArgument;
    IOLockLock(smuLock);
    volatile uint8_t *dst = reinterpret_cast<volatile uint8_t *>(fbAper->getVirtualAddress() + fwBufOff + dstOffset);
    const uint8_t *s = static_cast<const uint8_t *>(bytes);
    uint32_t i = 0;
    for (; i + 4 <= len; i += 4) {
        uint32_t v;
        memcpy(&v, s + i, 4);
        *reinterpret_cast<volatile uint32_t *>(dst + i) = v;
    }
    if (i < len) {
        uint32_t v = 0;
        memcpy(&v, s + i, len - i);
        *reinterpret_cast<volatile uint32_t *>(dst + i) = v;
    }
    __asm__ __volatile__("sfence" ::: "memory");
    IOLockUnlock(smuLock);
    return kIOReturnSuccess;
}

// Selector 105: submit GFX_CMD_ID_LOAD_IP_FW for the firmware already staged in fw_buf at fwBufOffset.
IOReturn PhxBringup::loadIpFw(uint32_t fwType, uint32_t fwBufOffset, uint32_t size, uint64_t out[4]) {
    if (!mmio || !fbAper)
        return kIOReturnNotReady;
    if ((fwBufOffset & 3) || size == 0 || static_cast<uint64_t>(fwBufOffset) + size > fwBufSize)
        return kIOReturnBadArgument;
    IOLockLock(smuLock);
    IOReturn r;
    if (!ringMc) {
        r = kIOReturnNotReady;
    } else {
        uint64_t mc = fwBufMc + fwBufOffset;
        uint32_t u[4] = {static_cast<uint32_t>(mc), static_cast<uint32_t>(mc >> 32), size, fwType};
        r = pspRunCmd(PHX_PSP_GFX_CMD_LOAD_IP_FW, u, 4, out);
    }
    IOLockUnlock(smuLock);
    return r;
}

// Selector 106: op 1 = SETUP_TMR (driver-managed TMR, Phoenix psp_13_0_4 is not in psp_skip_tmr), op 2 = AUTOLOAD_RLC.
IOReturn PhxBringup::pspCtl(uint32_t op, uint32_t arg, uint64_t out[4]) {
    if (!mmio || !fbAper)
        return kIOReturnNotReady;
    IOLockLock(smuLock);
    IOReturn r;
    const uint32_t size = arg ? arg : 0x400000u;
    if (!ringMc) {
        r = kIOReturnNotReady;
    } else if (op == 1 && ((size & 0xFFFu) || size > PHX_VRAM_TMR_CAP || (fbSize && !phxRangeFits(tmrOff, size, fbSize)))) {
        // refused, never cut short: a TMR smaller than LOAD_TOC asked for makes the PSP reject firmware later on
        r = kIOReturnBadArgument;
        IOLog("PhxBringup: TMR of 0x%x bytes refused (cap 0x%llx, VRAM %llu MiB)\n", size,
              (unsigned long long)PHX_VRAM_TMR_CAP, (unsigned long long)(fbSize >> 20));
    } else if (op == 1) {
        tmrSize = size;
        // psp_gfx_cmd_setup_tmr (Linux psp_prep_tmr_cmd_buf): buf_phy_addr = TMR MC address, buf_size,
        // bitfield(virt_phy_addr=1 => 0x2), system_phy_addr = the REAL system-physical address of the TMR
        // (amdgpu_gmc_vram_pa = mc - vram_start + vram_base_offset = fbPhys + tmrOff on this UMA part).
        uint64_t tmrPa = fbPhys + tmrOff;
        uint32_t u[6] = {static_cast<uint32_t>(tmrMc), static_cast<uint32_t>(tmrMc >> 32), size, 0x2u,
                         static_cast<uint32_t>(tmrPa), static_cast<uint32_t>(tmrPa >> 32)};
        r = pspRunCmd(PHX_PSP_GFX_CMD_SETUP_TMR, u, 6, out);
        if (r == kIOReturnSuccess)
            tmrSetUp = true;
    } else if (op == 2) {
        r = pspRunCmd(PHX_PSP_GFX_CMD_AUTOLOAD_RLC, nullptr, 0, out);
    } else {
        r = kIOReturnBadArgument;
    }
    IOLockUnlock(smuLock);
    return r;
}

// Selector 107: submit an arbitrary GPCOM command with six caller-supplied union dwords. For bring-up
// experiments (SETUP_TMR / LOAD_TOC parameter sweeps) without rebuilding the kext.
IOReturn PhxBringup::pspRaw(uint32_t cmdId, const uint32_t words[6], uint64_t out[4]) {
    if (!mmio || !fbAper)
        return kIOReturnNotReady;
    IOLockLock(smuLock);
    IOReturn r = ringMc ? pspRunCmd(cmdId, words, 6, out) : kIOReturnNotReady;
    IOLockUnlock(smuLock);
    return r;
}

// Polls the SMU response register for up to 2 s (Linux: usec_timeout * 20); 0 means no answer.
uint32_t PhxBringup::smuPoll() const {
    for (uint32_t i = 0; i < 200000; i++) {
        uint32_t r = rreg(PHX_SMU_RESP_REG);
        if (r)
            return r;
        IODelay(10);
    }
    return 0;
}

// One SMU 13.0.4 mailbox transaction, the sequence of Linux smu_msg_v1_send_msg().
IOReturn PhxBringup::smuMessage(uint32_t msg, uint32_t arg, uint32_t *resp, uint32_t *argAfter) {
    if (!mmio || !smuLock)
        return kIOReturnNotReady;
    IOLockLock(smuLock);
    // The first message of the boot skips the pre-poll (Linux SMU_FW_INIT): nothing may have been sent yet.
    if (smuUsed && smuPoll() == 0) {
        IOLockUnlock(smuLock);
        return kIOReturnBusy;
    }
    smuUsed = true;
    wreg(PHX_SMU_RESP_REG, 0);
    wreg(PHX_SMU_ARG_REG, arg);
    wreg(PHX_SMU_MSG_REG, msg);
    uint32_t r = smuPoll();
    *resp = r;
    *argAfter = rreg(PHX_SMU_ARG_REG);
    for (uint32_t i = 0; r == 1u && i < 5; i++)
        if (kSmuKept[i] == msg) {
            smuKeptArg[i] = arg;
            smuKeptSet[i] = true;
        }
    IOLockUnlock(smuLock);
    return r ? kIOReturnSuccess : kIOReturnTimeout;
}

bool PhxBringup::claimSession() { return OSCompareAndSwap(0, 1, &sessionOpen); }

void PhxBringup::releaseSession() { OSCompareAndSwap(1, 0, &sessionOpen); }

IOReturn PhxBringup::readRegs(uint32_t first, uint32_t count, uint32_t *out) {
    if (!mmio)
        return kIOReturnNotReady;
    uint64_t len = mmio->getLength();
    if ((static_cast<uint64_t>(first) + count) * 4 > len)
        return kIOReturnBadArgument;
    const bool gc = isGcRegRange(first, count);
    if (gc)
        gfxOffDisallow();
    volatile uint32_t *r = reinterpret_cast<volatile uint32_t *>(mmio->getVirtualAddress());
    for (uint32_t i = 0; i < count; i++)
        out[i] = r[first + i];
    if (gc)
        gfxOffAllow();
    return kIOReturnSuccess;
}

IOReturn PhxBringup::newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) {
    // the sysctls go up with the first client, from user space, rather than in start(): the bootloader injects this
    // kext into the boot collection, and it starts long before the rest of BSD
    if (!gSysctlUp && OSCompareAndSwap(0, 1, &gSysctlUp)) {
        sysctl_register_oid(&sysctl__debug_phxbos_flush);
        sysctl_register_oid(&sysctl__debug_phxbos_flush_bytes);
        sysctl_register_oid(&sysctl__debug_phx_hang_ms);
        sysctl_register_oid(&sysctl__debug_phx_hang_kills);
        sysctl_register_oid(&sysctl__debug_phx_hang_ticks);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_delay_ms);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_active);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_entries);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_exits);
        sysctl_register_oid(&sysctl__debug_phx_cgpg);
        sysctl_register_oid(&sysctl__debug_phx_ip_cg);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_drain_us);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_drain_arms);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_us);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_exit_us);
        sysctl_register_oid(&sysctl__debug_phx_gfxoff_exit_us_max);
        sysctl_register_oid(&sysctl__debug_phx_irq_eop_lost);
        sysctl_register_oid(&sysctl__debug_phx_wait_spin_us);
        sysctl_register_oid(&sysctl__debug_phx_fence_irq);
        sysctl_register_oid(&sysctl__debug_phx_pm_cycle);
        sysctl_register_oid(&sysctl__debug_phx_pm_state);
        sysctl_register_oid(&sysctl__debug_phx_fw_snapshot);
        sysctl_register_oid(&sysctl__debug_phx_gpu_boot_step);
        sysctl_register_oid(&sysctl__debug_phx_gpu_boot_ms);
        sysctl_register_oid(&sysctl__debug_phx_gpu_rebuilds);
        sysctl_register_oid(&sysctl__debug_phx_irq_state);
        sysctl_register_oid(&sysctl__debug_phx_irq_count);
        sysctl_register_oid(&sysctl__debug_phx_irq_wakeups);
        sysctl_register_oid(&sysctl__debug_phx_irq_polls);
        sysctl_register_oid(&sysctl__debug_phx_irq_overflows);
        sysctl_register_oid(&sysctl__debug_phx_irq_last_wptr);
        sysctl_register_oid(&sysctl__debug_phx_async_retire);
        sysctl_register_oid(&sysctl__debug_phx_vm_huge);
        sysctl_register_oid(&sysctl__debug_phx_bo_async_freed);
        sysctl_register_oid(&sysctl__debug_phx_va_async_unmaps);
        sysctl_register_oid(&sysctl__debug_phx_bo_sync_waits);
        sysctl_register_oid(&sysctl__debug_phx_async_pending);
        sysctl_register_oid(&sysctl__debug_phx_vm_map_pages);
        sysctl_register_oid(&sysctl__debug_phx_vm_frag_pages);
        sysctl_register_oid(&sysctl__debug_phx_vm_huge_2m);
        sysctl_register_oid(&sysctl__debug_phx_vm_map_us);
        sysctl_register_oid(&sysctl__debug_phx_vm_map_us_total);
    }
    if (type != PHXN_UC_TYPE)
        return kIOReturnBadArgument;
    IOAccelPhxNativeClient *client = OSTypeAlloc(IOAccelPhxNativeClient);
    if (!client)
        return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type) || !client->attach(this)) {
        client->release();
        return kIOReturnNoMemory;
    }
    if (!client->start(this)) {
        client->detach(this);
        client->release();
        return kIOReturnExclusiveAccess;
    }
    *handler = client;
    return kIOReturnSuccess;
}

// ---- user client ----------------------------------------------------------------------------------------

bool IOAccelPhxNativeClient::initWithTask(task_t owningTask, void *securityID, UInt32 type) {
    if (!IOUserClient::initWithTask(owningTask, securityID, type))
        return false;
    privileged = clientHasPrivilege(owningTask, kIOClientPrivilegeAdministrator) == kIOReturnSuccess;
    task = owningTask;
    lock = IOLockAlloc();
    bos = static_cast<Bo *>(IOMallocZero(sizeof(Bo) * PHXN_MAX_BOS));
    maps = static_cast<Map *>(IOMallocZero(sizeof(Map) * kMaxMaps));
    return lock && bos && maps;
}

bool IOAccelPhxNativeClient::start(IOService *provider) {
    owner = OSDynamicCast(PhxBringup, provider);
    if (!owner)
        return false;
    // E9: several processes at once, each in its own GPUVM context (vmidAlloc); the first one still marks the session
    if (owner->claimSession())
        sessionClaimed = true;
    owner->retain();
    return IOUserClient::start(provider);
}

void IOAccelPhxNativeClient::retireFences(uint64_t retired, bool publish) {
    while (PhxPendingFence *f = pendingFences.take(retired)) {
        if (publish)
            bcopy(&f->seq, f->destination, sizeof(f->seq));
        f->memory->release();
        IOFree(f, sizeof(*f));
    }
}

void IOAccelPhxNativeClient::dropDeferredAll() {
    while (defUnmapsHead) {
        DeferredUnmap *u = defUnmapsHead;
        defUnmapsHead = u->next;
        if (vmid && owner)
            owner->vmUnmap(vmid, u->va, u->size);
        defUnmapCount--;
        OSAddAtomic64(-1, &gAsyncPending);
        IOFree(u, sizeof(*u));
    }
    defUnmapsTail = nullptr;
    while (defBosHead) {
        DeferredBo *d = defBosHead;
        defBosHead = d->next;
        if (d->bo.host)
            hostUsed -= d->bo.size;
        else if (d->bo.domain == 2)
            gttUsed -= d->bo.size;
        else if (d->bo.bits & PHXN_PLACED_HI_POOL)
            hiUsed -= d->bo.size;
        else
            visUsed -= d->bo.size;
        boRelease(d->bo);
        defBoCount--;
        OSAddAtomic64(-1, &gAsyncPending);
        IOFree(d, sizeof(*d));
    }
    defBosTail = nullptr;
}

bool IOAccelPhxNativeClient::drainDeferred(uint64_t retired) {
    // Always unmap PTEs BEFORE releasing backing BOs so no valid PTE can ever point to freed RAM.
    while (defUnmapsHead && defUnmapsHead->retireSeq <= retired) {
        DeferredUnmap *u = defUnmapsHead;
        if (vmid && owner) {
            const IOReturn r = owner->vmUnmap(vmid, u->va, u->size);
            if (r != kIOReturnSuccess)
                return false;
        }
        defUnmapsHead = u->next;
        if (!defUnmapsHead)
            defUnmapsTail = nullptr;
        defUnmapCount--;
        OSAddAtomic64(-1, &gAsyncPending);
        IOFree(u, sizeof(*u));
    }
    bool anyBo = false;
    while (defBosHead && defBosHead->retireSeq <= retired) {
        DeferredBo *d = defBosHead;
        defBosHead = d->next;
        if (!defBosHead)
            defBosTail = nullptr;
        defBoCount--;
        OSAddAtomic64(-1, &gAsyncPending);
        if (d->bo.host)
            hostUsed -= d->bo.size;
        else if (d->bo.domain == 2)
            gttUsed -= d->bo.size;
        else if (d->bo.bits & PHXN_PLACED_HI_POOL)
            hiUsed -= d->bo.size;
        else
            visUsed -= d->bo.size;
        boRelease(d->bo);
        IOFree(d, sizeof(*d));
        anyBo = true;
    }
    if (anyBo)
        retireFences(retired);
    return true;
}

void IOAccelPhxNativeClient::freeAll() {
    retireFences(~0ull, false);
    dropDeferredAll();
    if (maps && vmid && owner) {
        for (int i = 0; i < kMaxMaps; i++) {
            if (maps[i].used) {
                owner->vmUnmap(vmid, maps[i].va, maps[i].size);
                maps[i].used = false;
            }
        }
    }
    if (!bos)
        return;
    for (uint32_t h = 1; h < PHXN_MAX_BOS; h++)
        if (bos[h].md)
            boRelease(bos[h]);
}

// The client lock excludes new submissions throughout teardown or retirement handoff.
bool IOAccelPhxNativeClient::releaseResources() {
    if (vmid && owner && !owner->vmidFree(vmid, lastSeq))
        return false;
    vmid = 0;
    freeAll();
    if (sessionClaimed && owner) {
        owner->releaseSession();
        sessionClaimed = false;
    }
    return true;
}

void PhxBringup::deferClient(IOAccelPhxNativeClient *client) {
    client->retain();
    IOLockLock(gpuLock);
    client->retiringNext = retiringClients;
    retiringClients = client;
    armHangLocked();
    IOLockUnlock(gpuLock);
}

void PhxBringup::reapClients() {
    if (!gpuLock)
        return;
    IOAccelPhxNativeClient *ready = nullptr;
    IOLockLock(gpuLock);
    const uint64_t retired = gpuRetiredLocked();
    IOAccelPhxNativeClient **link = &retiringClients;
    while (*link) {
        IOAccelPhxNativeClient *client = *link;
        if (client->lastSeq > retired) {
            link = &client->retiringNext;
            continue;
        }
        *link = client->retiringNext;
        client->retiringNext = ready;
        ready = client;
    }
    IOLockUnlock(gpuLock);
    // Never acquire a client lock while holding gpuLock (submit takes them in the opposite order).
    while (ready) {
        IOAccelPhxNativeClient *client = ready;
        ready = client->retiringNext;
        IOLockLock(client->lock);
        const bool released = client->releaseResources();
        IOLockUnlock(client->lock);
        if (!released)
            deferClient(client);
        client->release();
    }
}

IOReturn IOAccelPhxNativeClient::clientClose() {
    IOLockLock(lock);
    if (!closing) {
        closing = true;
        if (!releaseResources())
            owner->deferClient(this);
    }
    IOLockUnlock(lock);
    terminate();
    return kIOReturnSuccess;
}

void IOAccelPhxNativeClient::free() {
    // clientClose/clientDied retains an unfinished client in the provider's retirement list.
    // Failed initialization has no submissions and can be released immediately.
    if (!releaseResources())
        IOLog("PhxBringup: unexpected free of unfinished client; keeping its GPU resources pinned\n");
    if (bos)
        IOFree(bos, sizeof(Bo) * PHXN_MAX_BOS);
    if (maps)
        IOFree(maps, sizeof(Map) * kMaxMaps);
    if (lock)
        IOLockFree(lock);
    if (owner)
        owner->release();
    IOUserClient::free();
}

IOAccelPhxNativeClient::Bo *IOAccelPhxNativeClient::findBo(uint32_t h) {
    if (h == 0 || h >= PHXN_MAX_BOS || !bos[h].md)
        return nullptr;
    return &bos[h];
}

IOReturn IOAccelPhxNativeClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
    IOLockLock(lock);
    if (closing || owner->isStopped()) {
        IOLockUnlock(lock);
        return kIOReturnNotOpen;
    }
    Bo *b = findBo(type);
    if (!b) {
        IOLockUnlock(lock);
        return kIOReturnNotFound;
    }
    b->md->retain();
    *memory = b->md;
    *options = 0;
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

// Exact shape check, as in the contract: scalar counts and struct sizes must match.
static bool shape(const IOExternalMethodArguments *a, uint32_t sin, uint32_t sout, uint32_t stin, uint32_t stout) {
    return a->scalarInputCount == sin && a->scalarOutputCount == sout && a->structureInputSize == stin &&
           a->structureOutputSize == stout && !a->structureInputDescriptor && !a->structureOutputDescriptor;
}

IOReturn IOAccelPhxNativeClient::externalMethod(uint32_t selector, IOExternalMethodArguments *a,
                                                IOExternalMethodDispatch *, OSObject *, void *) {
    if (!owner || !owner->gateEnter())
        return kIOReturnNotReady;
    IOReturn result = kIOReturnNotReady;
    if (owner->beginAccess()) {
        result = dispatchMethod(selector, a);
        owner->endAccess();
    }
    owner->gateLeave();
    return result;
}

IOReturn IOAccelPhxNativeClient::dispatchMethod(uint32_t selector, IOExternalMethodArguments *a) {
    if (selector == PHXN_SEL_WAITSEQ)
        return doWaitSeq(a);
    if (selector == PHXN_SEL_TOPOLOGY)
        return doTopology(a);
    if (selector == PHXN_SEL_SURF_GPU_MARK)   // no client state: a ready mark must not wait behind a submission
        return doSurfGpuMark(a);

    IOLockLock(lock);
    IOReturn r;
    if (closing) {
        r = kIOReturnNotOpen;
    } else if (selector != PHXN_SEL_HELLO && !hello) {
        r = kIOReturnNotReady;
    } else {
        switch (selector) {
        case PHXN_SEL_HELLO:     r = doHello(a); break;
        case PHXN_SEL_QUERYINFO: r = doQueryInfo(a); break;
        case PHXN_SEL_READREGS:  r = doReadRegs(a); break;
        case PHXN_SEL_BOCREATE:  r = doBoCreate(a); break;
        case PHXN_SEL_BOFREE:    r = doBoFree(a); break;
        case PHXN_SEL_BOIMPORTHOST: r = doBoImportHost(a); break;
        case PHXN_SEL_GEMVA:     r = doGemVa(a); break;
        case PHXN_SEL_CTX:       r = doCtx(a); break;
        case PHXN_SEL_SUBMIT:    r = doSubmit(a); break;
        case PHXN_SEL_DBG_SMU:   r = doDbgSmu(a); break;
        case PHXN_SEL_DBG_PSP_RING: r = doDbgPspRing(a); break;
        case PHXN_SEL_DBG_VRAM_READ: r = doDbgVramRead(a); break;
        case PHXN_SEL_DBG_PSP_SUBMIT: r = doDbgPspSubmit(a); break;
        case PHXN_SEL_DBG_FW_STAGE: r = doDbgFwStage(a); break;
        case PHXN_SEL_DBG_PSP_LOADIPFW: r = doDbgLoadIpFw(a); break;
        case PHXN_SEL_DBG_PSP_CTL: r = doDbgPspCtl(a); break;
        case PHXN_SEL_DBG_PSP_RAW: r = doDbgPspRaw(a); break;
        case PHXN_SEL_DBG_WRITE_REG: r = doDbgWriteReg(a); break;
        case PHXN_SEL_DBG_VRAM_WRITE: r = doDbgVramWrite(a); break;
        case PHXN_SEL_DBG_DOORBELL: r = doDbgDoorbell(a); break;
        case PHXN_SEL_DBG_SYSMEM: r = doDbgSysMem(a); break;
        case PHXN_SEL_DBG_ADOPTQ: r = doDbgAdoptQueue(a); break;
        case PHXN_SEL_DBG_CLAIM: r = doDbgClaim(a); break;
        case PHXN_SEL_DBG_FWSNAP: r = doDbgFwSnap(a); break;
        case PHXN_SEL_DBG_GPUBOOT: r = doDbgGpuBoot(a); break;
        default:                 r = kIOReturnBadArgument; break;
        }
    }
    IOLockUnlock(lock);
    return r;
}

IOReturn IOAccelPhxNativeClient::doHello(IOExternalMethodArguments *a) {
    if (!shape(a, 2, 4, 0, 0))
        return kIOReturnBadArgument;
    if (a->scalarInput[1] != 0 && a->scalarInput[1] != PHXN_HELLO_F_MINOR)
        return kIOReturnBadArgument;
    if (a->scalarInput[0] != PHXN_ABI_VERSION)
        return kIOReturnUnsupported;
    hello = true;
    a->scalarOutput[0] = PHXN_ABI_VERSION | (a->scalarInput[1] ? static_cast<uint64_t>(PHXN_ABI_MINOR) << 16 : 0);
    a->scalarOutput[1] = PHX_KEXT_BUILD;
    a->scalarOutput[2] = PHXN_MAX_IBS;
    a->scalarOutput[3] = PHXN_VMID;
    return kIOReturnSuccess;
}

IOReturn IOAccelPhxNativeClient::doQueryInfo(IOExternalMethodArguments *a) {
    if (!shape(a, 0, 0, 0, sizeof(phxn_info)))
        return kIOReturnBadArgument;
    if ((defUnmapsHead || defBosHead) && owner->gpuReady())
        drainDeferred(owner->gpuRetired());
    phxn_info inf;
    bzero(&inf, sizeof(inf));
    inf.abi_version = PHXN_ABI_VERSION;
    inf.kext_build = PHX_KEXT_BUILD;
    inf.reserved[2] = PHXN_ABI_MINOR;
    inf.flags = PHXN_INFO_S1B_POSITIVE | PHXN_INFO_NATIVE_BOOT;
    inf.vmid = PHXN_VMID;
    inf.gb_addr_config = kGbAddrConfig;
    inf.gc_version = kGcVersion;
    inf.ring_size_dw = 4096;
    inf.max_ibs = PHXN_MAX_IBS;
    inf.vram_vis_total = kVisTotal;
    inf.vram_vis_free = kVisTotal - visUsed;
    inf.vram_hi_total = kHiTotal;
    inf.vram_hi_free = kHiTotal - hiUsed;
    inf.gtt_cap = kGttCap;
    inf.gtt_used = gttUsed;
    inf.gtt_max_bo = kGttMaxBo;
    inf.seq_emitted = emitted;
    inf.seq_retired = owner->gpuReady() ? owner->gpuRetired() : emitted;
    inf.va_low_first = 0x10000;
    inf.va_low_last = 0x7FFFFFFFFFFFull;
    inf.va_high_first = 0xFFFF800000000000ull;
    inf.va_high_last = 0xFFFFFFFFFFFFFFFFull;
    inf.max_bos = PHXN_MAX_BOS;
    inf.fence_slots = PHXN_FENCE_SLOTS;
    bcopy(&inf, a->structureOutput, sizeof(inf));
    return kIOReturnSuccess;
}

IOReturn IOAccelPhxNativeClient::doTopology(IOExternalMethodArguments *a) {
    if (!shape(a, 0, 0, 0, sizeof(phx_topology)))
        return kIOReturnBadArgument;
    const phx_topology *p = owner->capturedTopology();
    if (!p)
        return kIOReturnUnsupported;
    bcopy(p, a->structureOutput, sizeof(*p));
    return kIOReturnSuccess;
}

static constexpr uint64_t kGoldenTscUpper = 0x16a2d;
IOReturn IOAccelPhxNativeClient::doReadRegs(IOExternalMethodArguments *a) {
    if (a->scalarInputCount != 3 || a->scalarOutputCount != 0 || a->structureInputSize != 0)
        return kIOReturnBadArgument;
    uint64_t count = a->scalarInput[1];
    if (count < 1 || count > 16 || a->scalarInput[2] != 0xFFFFFFFFull || a->structureOutputSize != count * 4 ||
        a->scalarInput[0] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    // SMUIO's GOLDEN_TSC (upper 0x16a2d, lower 0x16a2e on Phoenix, SMUIO 13.0.7 base 0x16a00) is the 100 MHz counter the
    // CP stamps command buffers with: every client may read it (Mesa's AMDGPU_INFO_TIMESTAMP, which calibrates GPU
    // times against the host's; without it Metal's GPUStartTime/GPUEndTime were 0 in every app).
    const uint64_t first = a->scalarInput[0];
    const bool tsc = first >= kGoldenTscUpper && first + count <= kGoldenTscUpper + 2;
    if (!privileged && !tsc)
        return kIOReturnNotPrivileged;
    return owner->readRegs(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(count),
                           static_cast<uint32_t *>(a->structureOutput));
}

IOReturn IOAccelPhxNativeClient::doBoCreate(IOExternalMethodArguments *a) {
    if (!shape(a, 0, 4, sizeof(phxn_gem_create_in), 0))
        return kIOReturnBadArgument;
    const phxn_gem_create_in *in = static_cast<const phxn_gem_create_in *>(a->structureInput);
    uint64_t size = in->bo_size;
    if (size == 0 || size > ~0ull - 4095)
        return kIOReturnBadArgument;
    size = (size + 4095) & ~4095ull;
    uint64_t align = in->alignment;
    if (align && ((align & (align - 1)) || align > (2ull << 20)))
        return kIOReturnBadArgument;
    if (align < 4096)
        align = 4096;
    const uint64_t d = in->domains, f = in->domain_flags;
    if (d == 0 || (d & ~static_cast<uint64_t>(PHX_AMDGPU_GEM_DOMAIN_GTT | PHX_AMDGPU_GEM_DOMAIN_VRAM)))
        return kIOReturnUnsupported;
    if (f & (PHX_AMDGPU_GEM_CREATE_ENCRYPTED | PHX_AMDGPU_GEM_CREATE_CP_MQD_GFX9 | PHX_AMDGPU_GEM_CREATE_PREEMPTIBLE))
        return kIOReturnUnsupported;
    if (defUnmapsHead || defBosHead)
        drainDeferred(owner->gpuRetired());

    uint32_t domain, bits;
    uint64_t *pool;
    for (int attempt = 0;; attempt++) {
        if (d & PHX_AMDGPU_GEM_DOMAIN_VRAM) {
            if (phxRangeFits(visUsed, size, kVisTotal)) {
                domain = 4;
                bits = PHXN_PLACED_CPU_MAPPABLE | PHXN_PLACED_ZEROED;
                pool = &visUsed;
                break;
            }
            if ((f & PHX_AMDGPU_GEM_CREATE_NO_CPU_ACCESS) && !(f & PHX_AMDGPU_GEM_CREATE_CPU_ACCESS_REQUIRED) &&
                phxRangeFits(hiUsed, size, kHiTotal)) {
                domain = 4;
                bits = PHXN_PLACED_HI_POOL | PHXN_PLACED_ZEROED;
                pool = &hiUsed;
                break;
            }
        } else {
            if (size <= kGttMaxBo && phxRangeFits(gttUsed, size, kGttCap)) {
                domain = 2;
                bits = PHXN_PLACED_ZEROED;
                pool = &gttUsed;
                break;
            }
        }
        if (attempt == 0 && defBosTail) {
            OSAddAtomic64(1, &gBoSyncWaits);
            if (waitForSeq(defBosTail->retireSeq))
                drainDeferred(owner->gpuRetired());
            continue;
        }
        return kIOReturnNoMemory;
    }

    uint32_t h = 1;
    while (h < PHXN_MAX_BOS && bos[h].md)
        h++;
    if (h >= PHXN_MAX_BOS)
        return kIOReturnNoResources;

    // Page alignment only: the GPU maps BOs page by page, and the client picks the VA (GEMVA) with its own alignment.
    // Handed to IOBufferMemoryDescriptor, RADV's 64 KiB..2 MiB alignment made every allocation PHYSICALLY CONTIGUOUS
    // (XNU allocates an alignment above the page size with kmem_alloc_contig): once memory was fragmented, every
    // buffer of 8 MiB or more failed after a 400 ms search, and each Metal app spent ~0.8 s at launch (2026-10-21).
    (void)align;
    IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, kIODirectionInOut | kIOMemoryKernelUserShared, size, PAGE_SIZE);
    if (!md)
        return kIOReturnNoMemory;
    bzero(md->getBytesNoCopy(), size);
    *pool += size;
    bos[h] = Bo{md, size, domain, bits, static_cast<uint8_t *>(md->getBytesNoCopy()), false};
    a->scalarOutput[0] = h;
    a->scalarOutput[1] = size;
    a->scalarOutput[2] = domain;
    a->scalarOutput[3] = bits;
    return kIOReturnSuccess;
}

// Called under the client lock, so no later submission can race resource teardown.
bool IOAccelPhxNativeClient::waitForSeq(uint64_t target) {
    if (!owner->vmHealthy())
        return false;
    if (!target)
        return true;
    uint64_t retired = owner->gpuRetired();
    if (retired >= target)
        return true;
    if (__atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE)) {
        const uint64_t timeoutNs = 5000000000ull;
        int spinUs = gWaitSpinUs;
        if (spinUs < 0)
            spinUs = 0;
        else if (spinUs > 50)
            spinUs = 50;
        const uint64_t spinNs = static_cast<uint64_t>(spinUs) * 1000ull;
        const uint64_t startAbs = mach_absolute_time();
        while (retired < target) {
            uint64_t elapsedNs = 0;
            absolutetime_to_nanoseconds(mach_absolute_time() - startAbs, &elapsedNs);
            if (elapsedNs >= timeoutNs)
                break;
            if (elapsedNs < spinNs) {
                IODelay(10);
                retired = owner->gpuRetired();
            } else if (!owner->waitForFenceIrq(target, timeoutNs - elapsedNs, retired)) {
                IOSleep(1);
                retired = owner->gpuRetired();
            }
        }
        return retired >= target;
    }
    for (unsigned i = 0; i < 5000; i++) {
        if (owner->gpuRetired() >= target)
            return true;
        IOSleep(1);
    }
    return owner->gpuRetired() >= target;
}

bool IOAccelPhxNativeClient::waitIdle() {
    return waitForSeq(lastSeq);
}

IOReturn IOAccelPhxNativeClient::doBoFree(IOExternalMethodArguments *a) {
    if (!shape(a, 1, 0, 0, 0))
        return kIOReturnBadArgument;
    uint32_t h = static_cast<uint32_t>(a->scalarInput[0]);
    Bo *b = findBo(h);
    if (!b)
        return kIOReturnNotFound;
    uint64_t retired = owner->gpuRetired();
    if (defUnmapsHead || defBosHead) {
        if (!drainDeferred(retired))
            return kIOReturnTimeout;
    }
    if (lastSeq > retired && __atomic_load_n(&gAsyncRetire, __ATOMIC_ACQUIRE) &&
        owner->vmHealthy() && defBoCount < kMaxDeferredBos) {
        uint32_t mcnt = 0;
        for (int i = 0; i < kMaxMaps; i++)
            if (maps[i].used && maps[i].handle == h)
                mcnt++;
        if (defUnmapCount + mcnt <= kMaxDeferredUnmaps) {
            DeferredBo *db = static_cast<DeferredBo *>(IOMallocZero(sizeof(DeferredBo)));
            DeferredUnmap *uHead = nullptr, *uTail = nullptr;
            bool ok = db != nullptr;
            if (ok && mcnt) {
                for (int i = 0; i < kMaxMaps; i++) {
                    if (!maps[i].used || maps[i].handle != h)
                        continue;
                    DeferredUnmap *u = static_cast<DeferredUnmap *>(IOMallocZero(sizeof(DeferredUnmap)));
                    if (!u) {
                        ok = false;
                        break;
                    }
                    u->retireSeq = lastSeq;
                    u->va = maps[i].va;
                    u->size = maps[i].size;
                    if (!uHead)
                        uHead = uTail = u;
                    else {
                        uTail->next = u;
                        uTail = u;
                    }
                }
            }
            if (ok) {
                if (uHead) {
                    if (!defUnmapsHead)
                        defUnmapsHead = uHead;
                    else
                        defUnmapsTail->next = uHead;
                    defUnmapsTail = uTail;
                    defUnmapCount += mcnt;
                    for (int i = 0; i < kMaxMaps; i++)
                        if (maps[i].used && maps[i].handle == h)
                            maps[i].used = false;
                    OSAddAtomic64(static_cast<SInt64>(mcnt), &gVaAsyncUnmaps);
                    OSAddAtomic64(static_cast<SInt64>(mcnt), &gAsyncPending);
                }
                db->retireSeq = lastSeq;
                db->bo = *b;
                *b = Bo{};
                if (!defBosHead)
                    defBosHead = db;
                else
                    defBosTail->next = db;
                defBosTail = db;
                defBoCount++;
                OSAddAtomic64(1, &gBoAsyncFreed);
                OSAddAtomic64(1, &gAsyncPending);
                return kIOReturnSuccess;
            }
            if (db)
                IOFree(db, sizeof(*db));
            while (uHead) {
                DeferredUnmap *next = uHead->next;
                IOFree(uHead, sizeof(*uHead));
                uHead = next;
            }
        }
    }
    if (lastSeq > retired)
        OSAddAtomic64(1, &gBoSyncWaits);
    if (!waitIdle())
        return kIOReturnBusy;
    retired = owner->gpuRetired();
    if (defUnmapsHead || defBosHead) {
        if (!drainDeferred(retired))
            return kIOReturnTimeout;
    }
    retireFences(retired);
    for (int i = 0; i < kMaxMaps; i++)
        if (maps[i].used && maps[i].handle == h) {
            if (vmid && owner) {
                const IOReturn r = owner->vmUnmap(vmid, maps[i].va, maps[i].size);
                if (r != kIOReturnSuccess)
                    return r;
            }
            maps[i].used = false;
        }
    if (b->host)
        hostUsed -= b->size;
    else if (b->domain == 2)
        gttUsed -= b->size;
    else if (b->bits & PHXN_PLACED_HI_POOL)
        hiUsed -= b->size;
    else
        visUsed -= b->size;
    boRelease(*b);
    return kIOReturnSuccess;
}

void IOAccelPhxNativeClient::boRelease(Bo &b) {
    if (b.host)
        b.md->complete();
    b.md->release();
    b = Bo{};
}

// PHXN_SEL_BOIMPORTHOST (ABI 1.9, VK_EXT_external_memory_host): a BO over the caller's own pages, wired for as long as
// it lives, GPU-mapped later through GemVa like any other. The kext reported ABI 1.12 without it, so every import
// RADV made (no-copy buffers, IOSurface textures over their surfaces' pages) failed and fell back to copies
// (2026-10-20). in: [0] host VA [1] size (both page-aligned) [2] flags 0 [3] GPU VA 0; out: [0] handle [1] size
// [2] GPU VA 0 [3] placement bits.
IOReturn IOAccelPhxNativeClient::doBoImportHost(IOExternalMethodArguments *a) {
    if (!shape(a, 4, 4, 0, 0))
        return kIOReturnBadArgument;
    const uint64_t va = a->scalarInput[0], size = a->scalarInput[1];
    if (!va || !size || (va & 4095) || (size & 4095) || a->scalarInput[2] || a->scalarInput[3] || !task ||
        !phxRangeFits(va, size, ~0ull))
        return kIOReturnBadArgument;
    if (defUnmapsHead || defBosHead)
        drainDeferred(owner->gpuRetired());
    if (size > kHostMaxBo)
        return kIOReturnNoMemory;
    if (!phxRangeFits(hostUsed, size, kHostCap)) {
        if (defBosTail) {
            OSAddAtomic64(1, &gBoSyncWaits);
            if (waitForSeq(defBosTail->retireSeq))
                drainDeferred(owner->gpuRetired());
        }
        if (!phxRangeFits(hostUsed, size, kHostCap))
            return kIOReturnNoMemory;
    }
    uint32_t h = 1;
    while (h < PHXN_MAX_BOS && bos[h].md)
        h++;
    if (h >= PHXN_MAX_BOS)
        return kIOReturnNoResources;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(va, size, kIODirectionInOut, task);
    if (!md)
        return kIOReturnNoMemory;
    const IOReturn r = md->prepare();
    if (r != kIOReturnSuccess) {
        md->release();
        return r;
    }
    hostUsed += size;
    bos[h] = Bo{md, size, 2, 0, nullptr, true};
    a->scalarOutput[0] = h;
    a->scalarOutput[1] = size;
    a->scalarOutput[2] = 0;
    a->scalarOutput[3] = 0;
    return kIOReturnSuccess;
}

IOReturn IOAccelPhxNativeClient::doGemVa(IOExternalMethodArguments *a) {
    if (!shape(a, 0, 0, sizeof(phxn_gem_va), 0))
        return kIOReturnBadArgument;
    const phxn_gem_va *v = static_cast<const phxn_gem_va *>(a->structureInput);
    if (v->_pad || v->vm_timeline_point || v->vm_timeline_syncobj_out || v->num_syncobj_handles ||
        v->input_fence_syncobj_handles)
        return kIOReturnBadArgument;
    if (v->handle == 0 || (v->flags & PHX_AMDGPU_VM_PAGE_PRT))
        return kIOReturnUnsupported;
    if (v->operation == PHX_AMDGPU_VA_OP_CLEAR || v->operation == PHX_AMDGPU_VA_OP_REPLACE)
        return kIOReturnUnsupported;
    if (v->operation != PHX_AMDGPU_VA_OP_MAP && v->operation != PHX_AMDGPU_VA_OP_UNMAP)
        return kIOReturnBadArgument;
    Bo *b = findBo(v->handle);
    if (!b)
        return kIOReturnNotFound;
    if (!vaCanonical(v->va_address))
        return kIOReturnBadArgument;
    const uint64_t va = v->va_address & kVaMask;
    if (((v->va_address | v->offset_in_bo | v->map_size) & 4095) || v->map_size == 0)
        return kIOReturnBadArgument;
    if (va < 0x10000 || !phxRangeFits(va, v->map_size, 1ull << 48))
        return kIOReturnBadArgument;
    if (!phxRangeFits(v->offset_in_bo, v->map_size, b->size))
        return kIOReturnBadArgument;

    if (v->operation == PHX_AMDGPU_VA_OP_MAP) {
        if (defUnmapsHead || defBosHead) {
            if (!drainDeferred(owner->gpuRetired()))
                return kIOReturnTimeout;
        }
        int freei = -1;
        for (int i = 0; i < kMaxMaps; i++) {
            if (!maps[i].used) {
                if (freei < 0)
                    freei = i;
                continue;
            }
            if (va < maps[i].va + maps[i].size && maps[i].va < va + v->map_size)
                return kIOReturnBadArgument;
        }
        if (freei < 0)
            return kIOReturnNoMemory;
        uint64_t overlapSeq = 0;
        for (DeferredUnmap *u = defUnmapsHead; u; u = u->next) {
            if (va < u->va + u->size && u->va < va + v->map_size && u->retireSeq > overlapSeq)
                overlapSeq = u->retireSeq;
        }
        if (overlapSeq) {
            OSAddAtomic64(1, &gBoSyncWaits);
            if (!waitForSeq(overlapSeq))
                return kIOReturnBusy;
            if (!drainDeferred(owner->gpuRetired()))
                return kIOReturnTimeout;
        }
        maps[freei] = Map{true, v->handle, va, v->map_size, v->offset_in_bo, v->flags};
        if (owner->gpuReady()) {
            const IOReturn r = ensureVmid() ? owner->vmMap(vmid, va, b->md, v->offset_in_bo, v->map_size) : kIOReturnNoResources;
            if (r != kIOReturnSuccess) {
                if (r != kIOReturnTimeout)
                    maps[freei].used = false;
                return r;
            }
        }
        return kIOReturnSuccess;
    }
    for (int i = 0; i < kMaxMaps; i++) {
        if (maps[i].used && maps[i].handle == v->handle && maps[i].va == va && maps[i].size == v->map_size) {
            uint64_t retired = owner->gpuRetired();
            if (defUnmapsHead || defBosHead) {
                if (!drainDeferred(retired))
                    return kIOReturnTimeout;
            }
            if (lastSeq > retired && __atomic_load_n(&gAsyncRetire, __ATOMIC_ACQUIRE) &&
                owner->vmHealthy() && defUnmapCount < kMaxDeferredUnmaps) {
                DeferredUnmap *u = static_cast<DeferredUnmap *>(IOMallocZero(sizeof(DeferredUnmap)));
                if (u) {
                    u->retireSeq = lastSeq;
                    u->va = va;
                    u->size = v->map_size;
                    if (!defUnmapsHead)
                        defUnmapsHead = u;
                    else
                        defUnmapsTail->next = u;
                    defUnmapsTail = u;
                    defUnmapCount++;
                    maps[i].used = false;
                    OSAddAtomic64(1, &gVaAsyncUnmaps);
                    OSAddAtomic64(1, &gAsyncPending);
                    return kIOReturnSuccess;
                }
            }
            if (lastSeq > retired)
                OSAddAtomic64(1, &gBoSyncWaits);
            if (!waitIdle())
                return kIOReturnBusy;
            if (vmid) {
                const IOReturn r = owner->vmUnmap(vmid, va, v->map_size);
                if (r != kIOReturnSuccess)
                    return r;
            }
            maps[i].used = false;
            return kIOReturnSuccess;
        }
    }
    return kIOReturnBadArgument;
}

IOReturn IOAccelPhxNativeClient::doCtx(IOExternalMethodArguments *a) {
    if (!shape(a, 0, 0, sizeof(phxn_ctx), sizeof(phxn_ctx)))
        return kIOReturnBadArgument;
    phxn_ctx in, out;
    bcopy(a->structureInput, &in, sizeof(in));
    bzero(&out, sizeof(out));
    if (in.op == PHX_AMDGPU_CTX_OP_ALLOC_CTX) {
        uint32_t id = 1;
        while (id <= PHXN_MAX_CTX && ctx[id])
            id++;
        if (id > PHXN_MAX_CTX)
            return kIOReturnNoResources;
        ctx[id] = true;
        out.op = id;
    } else if (in.op == PHX_AMDGPU_CTX_OP_FREE_CTX) {
        if (in.ctx_id == 0 || in.ctx_id > PHXN_MAX_CTX || !ctx[in.ctx_id])
            return kIOReturnNotFound;
        ctx[in.ctx_id] = false;
    } else if (in.op != PHX_AMDGPU_CTX_OP_QUERY_STATE2) {
        return kIOReturnBadArgument;
    }
    bcopy(&out, a->structureOutput, sizeof(out));
    return kIOReturnSuccess;
}

bool IOAccelPhxNativeClient::ibCovered(uint64_t vaCanon, uint64_t bytes) {
    uint64_t cur = vaCanon & kVaMask;
    const uint64_t end = cur + bytes;
    while (cur < end) {
        if (lastIbMap >= 0 && lastIbMap < kMaxMaps) {
            const Map &mp = maps[lastIbMap];
            if (mp.used && (mp.flags & PHX_AMDGPU_VM_PAGE_EXECUTABLE) && cur >= mp.va && cur < mp.va + mp.size) {
                cur = mp.va + mp.size < end ? mp.va + mp.size : end;
                continue;
            }
        }
        bool ok = false;
        for (int i = 0; i < kMaxMaps; i++) {
            const Map &mp = maps[i];
            if (mp.used && (mp.flags & PHX_AMDGPU_VM_PAGE_EXECUTABLE) && cur >= mp.va && cur < mp.va + mp.size) {
                lastIbMap = i;
                cur = mp.va + mp.size < end ? mp.va + mp.size : end;
                ok = true;
                break;
            }
        }
        if (!ok)
            return false;
    }
    return true;
}

IOReturn IOAccelPhxNativeClient::doSubmit(IOExternalMethodArguments *a) {
    if (a->scalarInputCount != 0 || a->scalarOutputCount != 1 || a->structureOutputSize != 0 ||
        a->structureInputDescriptor || a->structureInputSize < 64 ||
        a->structureInputSize > 32 + 32 * PHXN_MAX_IBS)
        return kIOReturnBadArgument;
    const uint8_t *in = static_cast<const uint8_t *>(a->structureInput);
    phxn_cs_in h;
    bcopy(in, &h, sizeof(h));
    if (h.abi != PHXN_ABI_VERSION || h.num_ibs < 1 || h.num_ibs > PHXN_MAX_IBS ||
        a->structureInputSize != sizeof(h) + h.num_ibs * sizeof(phxn_cs_ib) || h.reserved != 0 ||
        (h.flags & ~PHXN_CS_HAS_FENCE))
        return kIOReturnBadArgument;
    if (h.ctx_id == 0 || h.ctx_id > PHXN_MAX_CTX || !ctx[h.ctx_id])
        return kIOReturnNotFound;

    for (uint32_t i = 0; i < h.num_ibs; i++) {
        phxn_cs_ib ib;
        bcopy(in + sizeof(h) + i * sizeof(ib), &ib, sizeof(ib));
        if (ib._pad || (ib.ip_type != PHX_AMDGPU_HW_IP_GFX && ib.ip_type != PHX_AMDGPU_HW_IP_COMPUTE) || ib.ip_instance != 0 || ib.ring != 0)
            return kIOReturnBadArgument;
        if (ib.ib_bytes == 0 || (ib.ib_bytes & 3) || ib.ib_bytes > 0xFFFFFu * 4)
            return kIOReturnBadArgument;
        if (!vaCanonical(ib.va_start) || (ib.va_start & 3))
            return kIOReturnBadArgument;
        if (ib.flags & (PHX_AMDGPU_IB_FLAG_CE | PHX_AMDGPU_IB_FLAG_RESET_GDS_MAX_WAVE_ID | PHX_AMDGPU_IB_FLAGS_SECURE |
                        PHX_AMDGPU_IB_FLAG_EMIT_MEM_SYNC))
            return kIOReturnUnsupported;
        if (ib.flags & ~static_cast<uint32_t>(PHX_AMDGPU_IB_FLAG_PREAMBLE | PHX_AMDGPU_IB_FLAG_PREEMPT |
                                              PHX_AMDGPU_IB_FLAG_TC_WB_NOT_INVALIDATE))
            return kIOReturnBadArgument;
        if (!ibCovered(ib.va_start, ib.ib_bytes))
            return kIOReturnBadArgument;
    }

    Bo *fb = nullptr;
    if (h.flags & PHXN_CS_HAS_FENCE) {
        fb = findBo(h.fence_handle);
        if (!fb)
            return kIOReturnNotFound;
        if (!fb->kva || (h.fence_offset & 7) || static_cast<uint64_t>(h.fence_offset) + 8 > fb->size)
            return kIOReturnBadArgument;   // the kernel writes the fence: not into a host import
    } else if (h.fence_handle || h.fence_offset) {
        return kIOReturnBadArgument;
    }

    if (owner->gpuReady()) {
        // E8: real execution on the adopted compute queue, IBs run in VMID 8
        uint64_t va[PHXN_MAX_IBS];
        uint32_t dw[PHXN_MAX_IBS];
        for (uint32_t i = 0; i < h.num_ibs; i++) {
            phxn_cs_ib ib;
            bcopy(in + sizeof(h) + i * sizeof(ib), &ib, sizeof(ib));
            va[i] = ib.va_start & kVaMask;
            dw[i] = ib.ib_bytes / 4;
        }
        // log the IBs RADV sends (first 96 dwords each) for bring-up: a client's first submissions only, as every
        // WindowServer frame dumped its IBs and the log held nothing else (2026-10-20)
        if (owner->debugEnabled() && emitted < 4) {
            for (uint32_t i = 0; i < h.num_ibs; i++) {
                for (int m = 0; m < kMaxMaps; m++) {
                    if (!maps[m].used || va[i] < maps[m].va || va[i] >= maps[m].va + maps[m].size)
                        continue;
                    Bo *bo = findBo(maps[m].handle);
                    if (!bo || !bo->kva)
                        break;
                    const uint32_t *d = reinterpret_cast<const uint32_t *>(bo->kva + maps[m].off + (va[i] - maps[m].va));
                    const uint32_t cnt = dw[i] < 96 ? dw[i] : 96;
                    for (uint32_t j = 0; j < cnt; j += 8)
                        IOLog("PhxIB %u.%u +%02x: %08x %08x %08x %08x %08x %08x %08x %08x\n", (unsigned)(emitted + 1), i, j,
                              d[j], j + 1 < cnt ? d[j + 1] : 0, j + 2 < cnt ? d[j + 2] : 0, j + 3 < cnt ? d[j + 3] : 0,
                              j + 4 < cnt ? d[j + 4] : 0, j + 5 < cnt ? d[j + 5] : 0, j + 6 < cnt ? d[j + 6] : 0,
                              j + 7 < cnt ? d[j + 7] : 0);
                    break;
                }
            }
        }
        flushBos();
        uint64_t seq = 0;
        phxn_cs_ib ib0;
        bcopy(in + sizeof(h), &ib0, sizeof(ib0));
        if (!ensureVmid())
            return kIOReturnNoResources;
        const uint64_t retiredNow = owner->gpuRetired();
        retireFences(retiredNow);
        if (defUnmapsHead || defBosHead)
            drainDeferred(retiredNow);
        PhxPendingFence *pending = fb ? static_cast<PhxPendingFence *>(IOMallocZero(sizeof(PhxPendingFence))) : nullptr;
        if (fb && !pending)
            return kIOReturnNoMemory;
        const IOReturn r = owner->gpuSubmit(vmid, ib0.ip_type == PHX_AMDGPU_HW_IP_GFX, va, dw, h.num_ibs, &seq);
        if (r != kIOReturnSuccess) {
            if (pending)
                IOFree(pending, sizeof(*pending));
            return r;
        }
        lastSeq = seq;
        emitted = seq;   // externalMethod already holds `lock`
        if (fb) {
            fb->md->retain();
            *pending = PhxPendingFence{seq, fb->kva + h.fence_offset, fb->md, nullptr};
            pendingFences.append(pending);
        }
        a->scalarOutput[0] = seq;
        return kIOReturnSuccess;
    }
    if (owner->gpuWasAdopted())
        return kIOReturnNotReady;   // the GPU was driven and is gone: never report work it did not run as finished
    // E1: no GPU behind the call; the submission retires at once, as in the mock.
    const uint64_t seq = ++emitted;
    if (fb)
        bcopy(&seq, fb->kva + h.fence_offset, sizeof(seq));
    a->scalarOutput[0] = seq;
    return kIOReturnSuccess;
}

IOReturn IOAccelPhxNativeClient::doDbgSmu(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 2, 2, 0, 0) || a->scalarInput[1] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    switch (a->scalarInput[0]) {
    case PHX_PPSMC_TestMessage:
    case PHX_PPSMC_GetPmfwVersion:
    case PHX_PPSMC_GetDriverIfVersion:
    // Note: VCN (0x06), JPEG (0x21), ISP (0x29), UMSCH (0x2D) are already power-gated by default
    // on Phoenix; sending PowerDownVcn while VCN is uninitialized stalls MP1 PMFW until reboot.
    case PHX_PPSMC_PowerUpVcn:
    case PHX_PPSMC_SetSoftMinGfxclk:
    case PHX_PPSMC_GetEnabledSmuFeatures:
    case PHX_PPSMC_SetHardMinSocclkByFreq:
    case PHX_PPSMC_SetSoftMinFclk:
    case PHX_PPSMC_SetSoftMinVcn:
    case PHX_PPSMC_EnableGfxImu:
    case PHX_PPSMC_GetGfxclkFrequency:
    case PHX_PPSMC_GetFclkFrequency:
    case PHX_PPSMC_AllowGfxOff:
    case PHX_PPSMC_DisallowGfxOff:
    case PHX_PPSMC_SetSoftMaxGfxClk:
    case PHX_PPSMC_SetHardMinGfxClk:
    case PHX_PPSMC_SetSoftMaxSocclkByFreq:
    case PHX_PPSMC_SetSoftMaxFclkByFreq:
    case PHX_PPSMC_SetSoftMaxVcn:
    case PHX_PPSMC_SetPowerLimitPercentage:
    case PHX_PPSMC_PowerUpJpeg:
    case PHX_PPSMC_SetHardMinFclkByFreq:
    case PHX_PPSMC_SetSoftMinSocclkByFreq:
    case PHX_PPSMC_AllowZstates:
    case PHX_PPSMC_IspStutterOff_MmhubPgEn:
        break;
    default:
        return kIOReturnNotPermitted;
    }
    uint32_t resp = 0, after = 0;
    IOReturn r = owner->smuMessage(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]),
                                   &resp, &after);
    a->scalarOutput[0] = resp;
    a->scalarOutput[1] = after;
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgPspRing(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 2, 4, 0, 0))
        return kIOReturnBadArgument;
    uint64_t out[4] = {0, 0, 0, 0};
    IOReturn r = owner->pspRing(static_cast<uint32_t>(a->scalarInput[0]), a->scalarInput[1], out);
    for (int i = 0; i < 4; i++)
        a->scalarOutput[i] = out[i];
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgVramRead(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (a->scalarInputCount != 2 || a->scalarOutputCount != 0 || a->structureInputSize != 0)
        return kIOReturnBadArgument;
    uint64_t off = a->scalarInput[0], count = a->scalarInput[1];
    if (count < 1 || count > 256 || off > 0xFFFFFFFFull || a->structureOutputSize != count * 4)
        return kIOReturnBadArgument;
    return owner->vramRead(static_cast<uint32_t>(off), static_cast<uint32_t>(count),
                           static_cast<uint32_t *>(a->structureOutput));
}

IOReturn IOAccelPhxNativeClient::doDbgPspSubmit(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 1, 4, 0, 0) || a->scalarInput[0] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    uint64_t out[4] = {0, 0, 0, 0};
    IOReturn r = owner->pspSubmit(static_cast<uint32_t>(a->scalarInput[0]), out);
    for (int i = 0; i < 4; i++)
        a->scalarOutput[i] = out[i];
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgFwStage(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (a->scalarInputCount != 1 || a->scalarOutputCount != 0 || a->structureOutputSize != 0)
        return kIOReturnBadArgument;
    if (a->structureInputDescriptor || !a->structureInput || a->structureInputSize == 0 ||
        a->structureInputSize > 4096 || a->scalarInput[0] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    return owner->fwStage(static_cast<uint32_t>(a->scalarInput[0]), a->structureInput, a->structureInputSize);
}

IOReturn IOAccelPhxNativeClient::doDbgLoadIpFw(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 3, 4, 0, 0) || a->scalarInput[0] > 0xFFFFFFFFull || a->scalarInput[1] > 0xFFFFFFFFull ||
        a->scalarInput[2] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    uint64_t out[4] = {0, 0, 0, 0};
    IOReturn r = owner->loadIpFw(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]),
                                 static_cast<uint32_t>(a->scalarInput[2]), out);
    for (int i = 0; i < 4; i++)
        a->scalarOutput[i] = out[i];
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgPspCtl(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 2, 4, 0, 0) || a->scalarInput[0] > 0xFFFFFFFFull || a->scalarInput[1] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    uint64_t out[4] = {0, 0, 0, 0};
    IOReturn r = owner->pspCtl(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]), out);
    for (int i = 0; i < 4; i++)
        a->scalarOutput[i] = out[i];
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgPspRaw(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 7, 4, 0, 0))
        return kIOReturnBadArgument;
    uint32_t w[6];
    for (int i = 0; i < 6; i++)
        w[i] = static_cast<uint32_t>(a->scalarInput[i + 1]);
    uint64_t out[4] = {0, 0, 0, 0};
    IOReturn r = owner->pspRaw(static_cast<uint32_t>(a->scalarInput[0]), w, out);
    for (int i = 0; i < 4; i++)
        a->scalarOutput[i] = out[i];
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgWriteReg(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 2, 1, 0, 0) || a->scalarInput[0] > 0xFFFFFFFFull || a->scalarInput[1] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    uint32_t rb = 0;
    IOReturn r = owner->writeReg(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]), &rb);
    a->scalarOutput[0] = rb;
    return r;
}

IOReturn IOAccelPhxNativeClient::doDbgVramWrite(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 2, 0, 0, 0) || a->scalarInput[0] > 0xFFFFFFFFull || a->scalarInput[1] > 0xFFFFFFFFull)
        return kIOReturnBadArgument;
    return owner->vramWrite(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]));
}

IOReturn IOAccelPhxNativeClient::doDbgDoorbell(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 3, 0, 0, 0))
        return kIOReturnBadArgument;
    return owner->doorbellWrite(a->scalarInput[0], a->scalarInput[1] | (a->scalarInput[2] << 32));
}

IOReturn IOAccelPhxNativeClient::doDbgSysMem(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 3, 2, 0, 0))
        return kIOReturnBadArgument;
    return owner->sysMem(a->scalarInput[0], a->scalarInput[1], a->scalarInput[2], &a->scalarOutput[0], &a->scalarOutput[1]);
}

IOReturn IOAccelPhxNativeClient::doDbgAdoptQueue(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 6, 0, 0, 0))
        return kIOReturnBadArgument;
    return owner->adoptQueue(a->scalarInput);
}

IOReturn IOAccelPhxNativeClient::doDbgClaim(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 1, 0, 0, 0) || a->scalarInput[0] != 1)
        return kIOReturnBadArgument;
    return owner->claimAccel();
}

IOReturn IOAccelPhxNativeClient::doDbgFwSnap(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    const bool data = a->scalarInputCount == 4 && a->scalarInput[0] == 3;
    if (a->scalarInputCount != 4 || a->scalarOutputCount || a->structureOutputSize || a->structureInputDescriptor ||
        (data ? !a->structureInput || !a->structureInputSize || a->structureInputSize > 4096 : a->structureInputSize != 0))
        return kIOReturnBadArgument;
    for (int i = 0; i < 4; i++)
        if (a->scalarInput[i] > 0xFFFFFFFFull)
            return kIOReturnBadArgument;
    return owner->fwSnap(static_cast<uint32_t>(a->scalarInput[0]), static_cast<uint32_t>(a->scalarInput[1]),
                         static_cast<uint32_t>(a->scalarInput[2]), static_cast<uint32_t>(a->scalarInput[3]), a->structureInput,
                         a->structureInputSize);
}

IOReturn IOAccelPhxNativeClient::doDbgGpuBoot(IOExternalMethodArguments *a) {
    if (!owner->debugEnabled())
        return kIOReturnUnsupported;
    if (!privileged)
        return kIOReturnNotPrivileged;
    if (!shape(a, 1, 2, 0, 0) || a->scalarInput[0] != 1)
        return kIOReturnBadArgument;
    return owner->coldBoot(a->scalarOutput);
}

// Write back and invalidate the CPU caches over every BO: CPU-written data must be in memory before the GPU reads
// it, and the CPU must not read stale lines after the GPU wrote. Coarse: WindowServer's BOs (full-screen surfaces
// among them) made this its hottest loop, hence debug.phxbos_flush.
void IOAccelPhxNativeClient::flushBos() {
    const int mode = gBosFlush;
    if (!mode)
        return;
    uint64_t bytes = 0;
    for (uint32_t h = 1; h < PHXN_MAX_BOS; h++) {
        if (!bos[h].kva)   // host imports: the CPU's own pages, which the GPU reads and writes snooped
            continue;
        const uint8_t *p = bos[h].kva;
        if (mode == 1) {
            for (uint64_t o = 0; o < bos[h].size; o += 64)
                __asm__ __volatile__("clflushopt (%0)" ::"r"(p + o) : "memory");
        } else {
            for (uint64_t o = 0; o < bos[h].size; o += 64)
                __asm__ __volatile__("clflush (%0)" ::"r"(p + o) : "memory");
        }
        bytes += bos[h].size;
    }
    __asm__ __volatile__("mfence" ::: "memory");
    OSAddAtomic64((SInt64)bytes, &gBosFlushBytes);
}

// WindowServer's composite marks for PhxAccel: the swap of a surface marked pending waits in NMXAccel until it is marked
// ready (nvSurfWaitReady), so WindowServer need not wait for each composite itself (commitAndWaitUntilSubmitted held
// its main thread ~1.7 ms a frame, 2026-10-26). They reached NMXAccel through NVIDIA's RM escape before; here the
// accelerator's own entry (callPlatformFunction "nvSurfVram", NVRM_ESC_SURF_DIRTY with the GPU-mark plane bit) takes
// them. The accelerator checks the caller is WindowServer.
struct PhxSurfShareEsc {   // NVRMSurfShareEsc, src/phxaccel/nvrm_surfshare_abi.h (version 2)
    uint32_t version, surfaceID, plane, hClient, hSrcClient, hSrcMemory, status, pad;
    uint64_t size;
};
static_assert(sizeof(PhxSurfShareEsc) == 40, "NVRMSurfShareEsc layout");
IOReturn IOAccelPhxNativeClient::doSurfGpuMark(IOExternalMethodArguments *a) {
    if (!shape(a, 2, 1, 0, 0))
        return kIOReturnBadArgument;
    static IOService *accel;
    static const OSSymbol *fn;
    if (!accel || accel->isInactive()) {
        if (accel) {
            accel->release();
            accel = nullptr;
        }
        IOService *s = IOService::copyMatchingService(IOService::serviceMatching("NMXAccel"));
        if (s && !OSCompareAndSwapPtr(nullptr, s, (void *volatile *)&accel))
            s->release();
        if (!accel)
            return kIOReturnNotFound;
    }
    if (!fn) {
        const OSSymbol *f = OSSymbol::withCStringNoCopy("nvSurfVram");
        if (f && !OSCompareAndSwapPtr(nullptr, (void *)f, (void *volatile *)&fn))
            f->release();
        if (!fn)
            return kIOReturnNoMemory;
    }
    PhxSurfShareEsc e{};
    e.version = 2;
    e.surfaceID = static_cast<uint32_t>(a->scalarInput[0]);
    e.plane = 0x80000000u | (a->scalarInput[1] ? 1u : 0u);   // NVRM_SS_PLANE_GPU_MARK | pending
    e.status = 0x80000002u;                                    // NVRM_SS_OFF unless the accelerator answers
    const IOReturn r = accel->callPlatformFunction(fn, false, &e, task, reinterpret_cast<void *>(0xE3), nullptr);   // NVRM_ESC_SURF_DIRTY
    a->scalarOutput[0] = r == kIOReturnSuccess ? e.status : 0x80000002u;
    return kIOReturnSuccess;
}

IOReturn IOAccelPhxNativeClient::doWaitSeq(IOExternalMethodArguments *a) {
    if (!hello)
        return kIOReturnNotReady;
    if (!shape(a, 3, 3, 0, 0))
        return kIOReturnBadArgument;
    IOLockLock(lock);
    if (closing) {
        IOLockUnlock(lock);
        return kIOReturnNotOpen;
    }
    uint64_t target = a->scalarInput[0];
    const uint64_t em = emitted;
    IOLockUnlock(lock);
    if (target == PHXN_SEQ_LAST)
        target = em;
    if (target > em)
        return kIOReturnBadArgument;
    if (owner->gpuReady()) {
        // E8: poll the RELEASE_MEM fence the adopted queue writes after each submission
        uint64_t timeout = a->scalarInput[1];
        if (timeout > PHXN_WAIT_CAP_NS)
            timeout = PHXN_WAIT_CAP_NS;
        int spinUs = gWaitSpinUs;
        if (spinUs < 0)
            spinUs = 0;
        else if (spinUs > 1000)
            spinUs = 1000;
        const uint64_t spinNs = static_cast<uint64_t>(spinUs) * 1000ull;
        const uint64_t startAbs = mach_absolute_time();
        uint64_t retired = owner->gpuRetired();
        while (retired < target) {
            uint64_t elapsedNs = 0;
            absolutetime_to_nanoseconds(mach_absolute_time() - startAbs, &elapsedNs);
            if (elapsedNs >= timeout)
                break;
            if (elapsedNs < spinNs) {
                IODelay(10);
                retired = owner->gpuRetired();
            } else if (__atomic_load_n(&gFenceIrq, __ATOMIC_ACQUIRE)) {
                if (!owner->waitForFenceIrq(target, timeout - elapsedNs, retired)) {
                    owner->waitSleepUs(150);
                    retired = owner->gpuRetired();
                }
            } else if (elapsedNs < 2000000ull) {
                // Microsecond-deadline sleep lets the CPU core enter C1/CC6 immediately instead of spinning
                owner->waitSleepUs(150);
                retired = owner->gpuRetired();
            } else if (elapsedNs < 10000000ull) {
                owner->waitSleepUs(500);
                retired = owner->gpuRetired();
            } else {
                IOSleep(1);
                retired = owner->gpuRetired();
            }
        }
        if (retired >= target) {
            // drop CPU cache lines so the CPU sees what the GPU wrote; under the lock, as another thread of the same
            // client (WindowServer) freed a BO mid-flush and the walk dereferenced its NULL descriptor (panic 2026-10-20)
            IOLockLock(lock);
            flushBos();
            retireFences(retired);
            if (defUnmapsHead || defBosHead)
                drainDeferred(retired);
            IOLockUnlock(lock);
        }
        a->scalarOutput[0] = retired < target;
        a->scalarOutput[1] = retired;
        a->scalarOutput[2] = em;
        return kIOReturnSuccess;
    }
    if (owner->gpuWasAdopted())
        return kIOReturnNotReady;
    a->scalarOutput[0] = 0;   // not busy: E1 retires every submission at once
    a->scalarOutput[1] = em;
    a->scalarOutput[2] = em;
    return kIOReturnSuccess;
}
