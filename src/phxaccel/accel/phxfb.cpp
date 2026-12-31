// PhxFB: the 780M's display as an IOFramebuffer that PhxAccel (NMXAccel) composites for WindowServer.
// Like NullMoth's NMIntelFB (phase 1), it takes over the mode the firmware (GOP) already lit, at boot in place of the
// firmware framebuffer (IONDRV), and writes nothing to the display engine: the scan-out surface is the boot console's
// (IOPlatformExpert::getConsoleInfo), the accelerator's display pipe copies each finished frame into a write-combined CPU
// mapping of it, and a timer at the panel's refresh (measured on the display engine, measureRefresh) stands in for the VBL
// interrupt WindowServer paces an accelerated display on.
#include <IOKit/IOLib.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <IOKit/graphics/IODisplay.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <pexpert/pexpert.h>
#include <kern/thread_call.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IORangeAllocator.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <libkern/OSAtomic.h>
#include <IOKit/IOCommandGate.h>
#include <sys/sysctl.h>
#include "nvrm_vram_abi.h"
#include "nvrm_gpuva_abi.h"
#include "phx_panel_timing.h"
#include "phx_edp_dsc120.h"

void phxAgdcInstall();   // phxagdc.cpp: the AppleGraphicsDeviceControl that reports this panel (debug.phxagdc)
void phxAgdcRemove();
void phxHoldInit(IOService *fb, unsigned bootHoldSec);   // phxagdc.cpp: debug.phxfb_hold keeps this framebuffer (and so the GPU) busy
void phxHoldAdd(IOService *fb);

#define PFBLOG(fmt, ...) IOLog("PhxFB: " fmt "\n", ##__VA_ARGS__)

static int gAlias = 1;
static bool gAliasSysctl;
SYSCTL_INT(_debug, OID_AUTO, phxfb_alias, CTLFLAG_RW | CTLFLAG_LOCKED, &gAlias, 0,
           "1 = frames are copied into the scan-out through its system-RAM address (the carve-out), 0 = through the GPU's BAR");

// The VBL tick. XNU's timer coalescing moves a kernel deadline by up to an eighth of its delay, at most 1 ms, so a
// 120 Hz tick could land anywhere in the first millisecond after the vblank it stands for. The system-critical urgency
// that is never moved is not exported to kexts (thread_call_enter_delayed_with_leeway), so the tick is armed 1.5 ms
// early and re-armed for its deadline from there, each stage with an eighth of the previous slop, until less than
// 50 us remain (debug.phxfb_vbl_staged, 0 = one plain deadline). The lateness of each tick is summed for the
// measurements, and nvrm-accel.cpp times its presents against the last tick (gPhxVblLastAbs, gPhxFrameAbs).
static int gVblStaged = 1;
static int gVblIdleCoalesce = 1;
static int gVblOnDemand = 1;
static int gVblSlot1IdleHz = 2; // 0 = off (keep active/DRR Hz), 1..10 = slow-pace Slot 1 when Slot 0 is disabled & idle
static int gVblEnMask = 0;
static SInt64 gVblN, gVblLateUsSum, gVblLateUsMax, gVblStops, gVblKicks;
uint64_t gPhxVblLastAbs, gPhxFrameAbs;
volatile uint64_t gPhxVblSeq;   // ticks so far, counted before the handlers run: the display pipe completes on the next one
volatile int32_t gPhxVsyncPending = 0;
volatile int gPhxBacklightDark = 0;
volatile uint64_t gPhxLastPresentAbs = 0;
static int gDrrEnable = 0;
static int gDrrMinHz = 48;
static int gDrrMaxHz = 120;
static int gDrrCurHz = 48;
static int gDrrIdleMs = 200;
static int gDrrBoostHz = 0;
static int gDrrDcnPg = 0;
static volatile int gDrrInIdle = 0;
static SInt64 gDrrTransitions = 0;

static int phxfb_vbl_ondemand_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_drr_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_boost_hz_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_drr_recal_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_dcn_pg_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_dsc120_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_wake_test_sysctl SYSCTL_HANDLER_ARGS;
static int gPanelStep = 0, gPanelMs = 0, gPanelRestores = 0;

SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_staged, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblStaged, 0,
           "1 = the VBL tick is armed early and re-armed until its deadline (little coalescing slop), 0 = one plain deadline");
SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_idle_coalesce, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblIdleCoalesce, 0,
           "1 = automatically skip staged VBL early wakeups when no frame was presented recently");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_vbl_ondemand, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_vbl_ondemand_sysctl, "I",
            "1 = stop VBL timer when all VBL interrupt slots are disabled (0 Hz static idle), 0 = always tick");
SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_slot1_idle_hz, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblSlot1IdleHz, 0,
           "idle VBL heartbeat Hz when Slot 0 is disabled and DRR is idle (0 = off, 1..10, default 2)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_en_mask, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblEnMask, 0,
           "bitmask of currently enabled VBL interrupt slots");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_n, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblN, "VBL ticks fired");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_stops, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblStops, "VBL timer stops into 0 Hz static idle");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_kicks, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblKicks, "VBL timer re-arms from idle or slow wait");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_sum, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsSum, "microseconds the VBL ticks fired past their deadlines, summed");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_max, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsMax, "the latest VBL tick, microseconds past its deadline (writable: 0 restarts it)");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_drr, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_drr_sysctl, "I",
            "1 = enable kernel ProMotion/VRR dynamic refresh rate (OTG_V_TOTAL), 0 = fixed base refresh");
SYSCTL_INT(_debug, OID_AUTO, phxfb_drr_min_hz, CTLFLAG_RW | CTLFLAG_LOCKED, &gDrrMinHz, 0,
           "minimum idle refresh rate in Hz when DRR is active (30..120, default 48)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_drr_max_hz, CTLFLAG_RW | CTLFLAG_LOCKED, &gDrrMaxHz, 0,
           "maximum active refresh rate in Hz when DRR is active (48..120)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_drr_cur_hz, CTLFLAG_RD | CTLFLAG_LOCKED, &gDrrCurHz, 0,
           "current hardware refresh rate in Hz");
SYSCTL_INT(_debug, OID_AUTO, phxfb_drr_idle_ms, CTLFLAG_RW | CTLFLAG_LOCKED, &gDrrIdleMs, 0,
           "ms without frame present before DRR drops to min_hz (50..5000)");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_drr_transitions, CTLFLAG_RD | CTLFLAG_LOCKED, &gDrrTransitions,
            "count of DRR refresh-rate transitions");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_boost_hz, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_boost_hz_sysctl, "I",
            "single-pipe uncompressed base refresh rate in Hz (48..85, 0 = restore boot GOP timing)");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_drr_recalibrate, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_drr_recal_sysctl, "I",
            "write 1 = re-measure live OTG0 base refresh/VTotal (e.g. after 120 Hz DSC+ODM activation)");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_dcn_pg, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_dcn_pg_sysctl, "I",
            "1 = power-gate unused DCN 3.1.4 planes/DSC blocks (DC_IP_REQUEST_CNTL + DOMAIN_POWER_GATE), 0 = power on");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_dsc120, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_dsc120_sysctl, "I",
            "1 = the panel runs at 120 Hz (ODM 2:1, DSC); write 1 = switch it from the firmware's mode, 0 = back, if the driver switched it");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_wake_test, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_wake_test_sysctl, "I",
            "write 1 = display off, back to the firmware's mode as after S4, display on: tries the way back to 120 Hz without a sleep");
SYSCTL_INT(_debug, OID_AUTO, phxfb_panel_step, CTLFLAG_RD | CTLFLAG_LOCKED, &gPanelStep, 0,
           "how the last switch to 120 Hz ended (EdpStep: 0 = done, 1 = not this panel in the firmware's mode, 2..6 = failed, undone)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_panel_ms, CTLFLAG_RD | CTLFLAG_LOCKED, &gPanelMs, 0, "and how long it took");
SYSCTL_INT(_debug, OID_AUTO, phxfb_panel_restores, CTLFLAG_RD | CTLFLAG_LOCKED, &gPanelRestores, 0,
           "wakes after which the panel had lost its mode and got it back");
int phxSpawnHdmi(int enable);
static int phxfb_hdmi_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phxfb_hdmi, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_hdmi_sysctl, "I",
            "1 = spawn PhxHDMIHead (external 1080p60 HDMI head), 0 = terminate it");

// DCN 3.1.4 Zero-Copy GART scan-out (Track P1): default 0 (OFF) so boot stays 100% on the proven SSE copy path.
//   0 = off (return HOME to VRAM offset 0), 1 = 2 s GART loopback self-test (auto-reverts),
//   2 = 5 s real IOSurface zero-copy trial (auto-reverts), 3 = continuous real IOSurface zero-copy.
volatile int gPhxZcMode = 0;
static int gZcState = 0;
static int gZcPteLo = 0x77;          // VALID | SYSTEM | SNOOPED | EXEC | READ | WRITE
static int gZcPteHi = 0x00040000;    // MTYPE=4 << 48 (proven Phoenix GFX11 snooped sysram PTE)
static int gZcMmhub = 1;             // 1 = program MMHUB + DCN VMID0/15, 0 = DCN VMID0/15 only
static SInt64 gZcFlips = 0, gZcFallbacks = 0, gZcSlotMaps = 0, gZcFlipUs = 0, gZcFlipUsSum = 0;
static int phxfb_zerocopy_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phxfb_zerocopy, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_zerocopy_sysctl, "I",
            "DCN 3.1.4 zero-copy scanout: 0=off, 1=2s GART loopback test, 2=5s real ZC trial, 3=continuous ZC");
SYSCTL_INT(_debug, OID_AUTO, phxfb_zc_state, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcState, 0,
           "zero-copy engine status (0=idle, 100=loopback OK, 200/201=trial, 300/301=continuous, <0=error)");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_zc_flips, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcFlips,
            "count of successful zero-copy hardware page flips");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_zc_fallbacks, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcFallbacks,
            "count of frames that fell back to SSE copy while zero-copy was active");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_zc_slot_maps, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcSlotMaps,
            "count of IOSurface GART slot PTE mappings performed");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_zc_flip_us, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcFlipUs,
            "microseconds taken by the last zero-copy flip");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_zc_flip_us_sum, CTLFLAG_RD | CTLFLAG_LOCKED, &gZcFlipUsSum,
            "total microseconds spent in zero-copy flips");
SYSCTL_INT(_debug, OID_AUTO, phxfb_zc_pte_lo, CTLFLAG_RW | CTLFLAG_LOCKED, &gZcPteLo, 0,
           "low 32-bit PTE flags for DCN GART system-RAM pages (default 0x77)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_zc_pte_hi, CTLFLAG_RW | CTLFLAG_LOCKED, &gZcPteHi, 0,
           "high 32-bit PTE flags for DCN GART system-RAM pages (default 0x00040000 = MTYPE 4)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_zc_mmhub, CTLFLAG_RW | CTLFLAG_LOCKED, &gZcMmhub, 0,
           "1 = program MMHUB VM + DCN VMID0/15, 0 = DCN VMID0/15 only");

static struct sysctl_oid *const kFbOids[] = { &sysctl__debug_phxfb_alias, &sysctl__debug_phxfb_vbl_staged,
                                              &sysctl__debug_phxfb_vbl_idle_coalesce, &sysctl__debug_phxfb_vbl_ondemand,
                                              &sysctl__debug_phxfb_vbl_slot1_idle_hz,
                                              &sysctl__debug_phxfb_vbl_en_mask, &sysctl__debug_phxfb_vbl_n,
                                              &sysctl__debug_phxfb_vbl_stops, &sysctl__debug_phxfb_vbl_kicks,
                                              &sysctl__debug_phxfb_vbl_late_us_sum, &sysctl__debug_phxfb_vbl_late_us_max,
                                              &sysctl__debug_phxfb_drr, &sysctl__debug_phxfb_drr_min_hz,
                                              &sysctl__debug_phxfb_drr_max_hz, &sysctl__debug_phxfb_drr_cur_hz,
                                              &sysctl__debug_phxfb_drr_idle_ms, &sysctl__debug_phxfb_drr_transitions,
                                              &sysctl__debug_phxfb_boost_hz, &sysctl__debug_phxfb_drr_recalibrate,
                                              &sysctl__debug_phxfb_dcn_pg, &sysctl__debug_phxfb_dsc120,
                                              &sysctl__debug_phxfb_wake_test, &sysctl__debug_phxfb_panel_step,
                                              &sysctl__debug_phxfb_panel_ms, &sysctl__debug_phxfb_panel_restores,
                                              &sysctl__debug_phxfb_hdmi,
                                              &sysctl__debug_phxfb_zerocopy, &sysctl__debug_phxfb_zc_state,
                                              &sysctl__debug_phxfb_zc_flips, &sysctl__debug_phxfb_zc_fallbacks,
                                              &sysctl__debug_phxfb_zc_slot_maps, &sysctl__debug_phxfb_zc_flip_us,
                                              &sysctl__debug_phxfb_zc_flip_us_sum, &sysctl__debug_phxfb_zc_pte_lo,
                                              &sysctl__debug_phxfb_zc_pte_hi, &sysctl__debug_phxfb_zc_mmhub };

// The panel's backlight is the display block's PWM (DCN 3.1.4 PWRSEQ0, segment 2 base 0x34c0): ACPI's _BCM only asks the
// GPU driver through ATIF (AFN7), and the firmware leaves the PWM on at full duty (period 4000, 12 bits). It is set as
// Linux's panel_cntl does without DMUB: lock the group, write the active count, unlock, wait for the pending update.
// tools/phxctl/phxbl does the same from user space. -phxbloff leaves the panel without a brightness control.
enum : uint32_t { kBlPwrSeq = 0x34c0 + 0x2f14, kBlCntl = 0x34c0 + 0x2f19, kBlPeriod = 0x34c0 + 0x2f1b, kBlLock = 0x34c0 + 0x2f1c };
// The firmware runs both PWM generators, PWRSEQ0 and PWRSEQ1 (+0x6c), at full duty, and PWRSEQ0 alone left the panel's
// brightness as it was (2026-10-25: eDP DPCD 0x721 says the panel follows its PWM pin): both get the level.
static constexpr uint32_t kBlSeqs[] = { 0, 0x2f85 - 0x2f19 };
static constexpr uint32_t kBlMax = 1024;   // the brightness parameter's range
class PhxAMDFB;
static IOService *phxBacklightCreate(PhxAMDFB *fb);

static volatile UInt32 gAllocCookieSeq = 1;
static inline uint64_t nextAllocCookie() {
    uint32_t c = (uint32_t)OSIncrementAtomic(&gAllocCookieSeq);
    return 0x5048580000000000ull | (c ? c : 1);
}

class PhxAMDFB : public IOFramebuffer {
    OSDeclareDefaultStructors(PhxAMDFB)
    friend class PhxHDMIHead;
    friend int phxSpawnHdmi(int enable);
private:
    IOPCIDevice *fPCI = nullptr;
    IOMemoryMap *fSurfMap = nullptr;   // write-combined CPU view of the scan-out surface through the BAR
    // The same surface through its system-RAM address: the 780M's VRAM is a carve-out of system memory, and amdgpu maps
    // it there on APUs rather than through the BAR. Through the BAR a 2560x1600 frame took ~110 ms to copy (~7 fps, the
    // whole desktop lagged, 2026-10-20). This view comes out write-back although it asks for write-combined (frames
    // copied with plain stores stayed in the CPU cache: stripes), so the display pipe writes it with non-temporal stores.
    IOMemoryMap *fAliasMap = nullptr;
    IOMemoryMap *fMmio = nullptr;      // BAR5, for the backlight PWM
    IOService *fBacklight = nullptr;   // the brightness parameter handler, named "backlight"
    unsigned fAliasTries = 0;
    volatile UInt32 fAliasBusy = 0;
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; volatile int32_t enabled = 0; };
    Irq fVbl[4], fConnect;   // IOFramebuffer itself and, when it asks, IOAccelDisplayPipe each register a VBL handler
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0;
    volatile int32_t fVblArmed = 0;
    volatile int32_t fVblSlowWait = 0;
    volatile bool fStopping = false;
    bool fBeside = false;   // another framebuffer (the firmware's IONDRV one) already drives this GPU: not the console
    IOPhysicalAddress fBase = 0;
    uint32_t fWidth = 0, fHeight = 0, fRowBytes = 0;
    static constexpr uint64_t kFrameNs = 16666667ull;   // 60 Hz, when the refresh cannot be measured
    uint64_t fFrameNs = kFrameNs;
    uint32_t fRefreshMilliHz = 60000, fHTotal = 0, fVTotal = 0;
    uint32_t fBaseMaxMilliHz = 60000, fCurMilliHz = 60000;
    IOLock *fDrrLock = nullptr;
    bool fBoostSaved = false, fMsaIgnoreSet = false;
    uint32_t fOrigDtoPhase = 0, fOrigDtoModulo = 0, fOrigDppParam = 0, fOrigDppCtrl = 0;

    // Display power and the panel's mode. fPowerLock is the outermost (fPowerLock -> fZcLock -> fDrrLock); switchPanel()
    // alone holds all three.
    IOLock *fPowerLock = nullptr;
    phx::EdpDsc120 fEdp;
    struct PanelMode {
        uint32_t odm, dto;
        bool dsc120;
        bool dead() const { return odm == 0xFFFFFFFFu; }
        bool operator!=(const PanelMode &m) const { return odm != m.odm || dto != m.dto; }
    } fSleepMode = {};
    bool fPmSlept = false;             // between systemPower(false) and systemPower(true): the power may have been cut

    // DCN 3.1.4 Zero-Copy flat GART state (guarded by fZcLock)
    static constexpr uint64_t kDcnGartVa         = 0x7FFF00000000ull;
    static constexpr uint32_t kDcnGartSlots      = 4u;
    static constexpr uint64_t kDcnGartSlotBytes  = 0x02000000ull; // 32 MiB per slot (8192 pages)
    static constexpr uint32_t kDcnGartSlotPages  = 8192u;
    static constexpr uint64_t kDcnGartTotalBytes = kDcnGartSlots * kDcnGartSlotBytes; // 128 MiB
    static constexpr uint32_t kDcnGartTotalPages = kDcnGartSlots * kDcnGartSlotPages; // 32768 PTEs
    static constexpr uint64_t kDcnGartPtOff      = 0x05000000ull; // 80 MiB into VRAM (above 64..80M fw_buf, below 128M TMR)
    static constexpr uint64_t kDcnGartPtBytes    = kDcnGartTotalPages * 8ull;         // 256 KiB
    static constexpr uint64_t kDcnGartScratchOff = kDcnGartPtOff + kDcnGartPtBytes;   // 4 KiB dummy page
    static constexpr uint32_t kHubpStride        = 0xDCu;
    static constexpr uint32_t kDppStride         = 0x16Bu;

    struct ZcSlot {
        bool used = false;
        uint32_t surfId = 0;
        OSObject *surf = nullptr;
        IOMemoryDescriptor *md = nullptr;
        uint64_t bytes = 0;
        uint64_t lastSeq = 0;
    };
    IOLock *fZcLock = nullptr;
    thread_call_t fZcRevertCall = nullptr;
    IOMemoryMap *fZcPtMap = nullptr;
    uint64_t fZcFbPhys = 0, fZcFbMcBase = 0, fZcFbSize = 0, fZcAperPhys = 0, fZcAperLen = 0;
    bool fZcHwReady = false, fZcFlipped = false, fZcSavedOrig = false, fZcResumeOnWake = false;
    bool fZcPipeAptInit[2] = { false, false };
    uint32_t fZcOrigSurfCfg[2] = { 8u, 8u };
    uint32_t fZcOrigDppFmt[2]  = { 8u, 8u };
    uint32_t fZcOrigPitch[2]   = { 0u, 0u };
    int fZcCurSlot = -1, fZcPrevSlot = -1;
    uint64_t fZcSeq = 0;
    ZcSlot fZcSlots[kDcnGartSlots] = {};
    uint8_t fOrigDpcd107 = 0x10;
    phx::PanelTiming fPanelTiming = {};
    bool fPanelTimingValid = false;
    static constexpr unsigned kBootHoldSec = 120;   // the boot daemon releases it sooner (debug.phxfb_hold=0)
    // The accelerator is NullMoth's, written against an NVIDIA RM: it backs each IOAccel surface with "VRAM" from the
    // framebuffer (nvAllocVram) and a GPU address from the RM (nvGpuVaAlloc/Map). On the 780M nothing on the GPU reads
    // those surfaces -- the display pipe copies finished frames by CPU, and RADV keeps its own GPU addresses in
    // PhxBringup -- so VRAM here is physically contiguous system memory (the 780M has no other kind) and a GPU address
    // is a number from a private range that never enters a page table. Without them every surface_flush WindowServer
    // makes failed ("failed to alloc GART space"), 30 times a second, and no frame reached the panel (2026-10-20).
    static constexpr uint64_t kVaBase = 0x100000000000ull, kVaSize = 1ull << 40, kVramCap = 1024ull << 20;
    IORangeAllocator *fVa = nullptr;
    volatile SInt64 fVramBytes = 0;
    volatile SInt32 fHandles = 0;
    unsigned fRmLogged = 0;
    // VRAM comes from one physically contiguous pool taken at start, while memory is still unfragmented: allocated one
    // by one, a 16 MB surface found no contiguous run hours into a session, and when WindowServer re-allocated its frame
    // on display wake the panel kept the frame from before the display slept (2026-10-21). An allocation is a
    // sub-descriptor of the pool (its handle); past the pool each one is contiguous memory of its own, as before.
    static constexpr uint64_t kPoolTry[3] = { 512ull << 20, 256ull << 20, 128ull << 20 };
    IOBufferMemoryDescriptor *fPool = nullptr;
    IORangeAllocator *fPoolRange = nullptr;
    uint8_t *fPoolKva = nullptr;
    uint64_t fPoolPhys = 0, fPoolBytes = 0;

    void poolInit() {
        for (uint64_t bytes : kPoolTry) {
            IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
            if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
            if (!b) continue;
            fPoolRange = IORangeAllocator::withRange(bytes, PAGE_SIZE, 0, IORangeAllocator::kLocking);
            if (!fPoolRange) { b->complete(); b->release(); return; }
            fPool = b; fPoolKva = (uint8_t *)b->getBytesNoCopy(); fPoolBytes = bytes;
            fPoolPhys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
            PFBLOG("VRAM pool: %llu MB at phys 0x%llx", bytes >> 20, fPoolPhys);
            return;
        }
        PFBLOG("VRAM pool: no contiguous run of %llu MB or less, every allocation on its own", kPoolTry[2] >> 20);
    }
    void poolFree() {
        OSSafeReleaseNULL(fPoolRange);
        if (fPool) { fPool->complete(); OSSafeReleaseNULL(fPool); }
        fPoolKva = nullptr; fPoolPhys = fPoolBytes = 0;
    }

    bool poolAlloc(NVRMVramRequest *r, uint64_t bytes) {
        IORangeScalar off = 0;
        if (!fPoolRange || !fPoolRange->allocate(bytes, &off, PAGE_SIZE)) return false;
        IOSubMemoryDescriptor *s = IOSubMemoryDescriptor::withSubRange(fPool, off, bytes, kIODirectionInOut);
        if (!s) { fPoolRange->deallocate(off, bytes); return false; }
        bzero(fPoolKva + off, bytes);
        r->handle = s; r->kva = fPoolKva + off; r->actualSize = bytes; r->allocationCookie = nextAllocCookie();
        r->phys = fPoolPhys + off;
        return true;
    }

    IOReturn vramAlloc(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION || !r->size) return kIOReturnBadArgument;
        const uint64_t bytes = round_page_64(r->size);
        if ((uint64_t)OSAddAtomic64((SInt64)bytes, &fVramBytes) + bytes > kVramCap) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes refused, %lld already out (cap %llu)", bytes, fVramBytes, kVramCap);
            return kIOReturnNoMemory;
        }
        if (poolAlloc(r, bytes)) {
            r->mappedTotal = (uint64_t)fVramBytes;
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx from the pool (%lld out)", bytes, r->phys, fVramBytes);
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
        if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
        if (!b) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: no contiguous %llu bytes", bytes);
            return kIOReturnNoMemory;
        }
        bzero(b->getBytesNoCopy(), bytes);
        r->handle = b; r->kva = b->getBytesNoCopy(); r->actualSize = bytes; r->allocationCookie = nextAllocCookie();
        r->phys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
        r->mappedTotal = (uint64_t)fVramBytes;
        if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx (%lld out)", bytes, r->phys, fVramBytes);
        return kIOReturnSuccess;
    }
    IOReturn vramFree(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
        if (IOSubMemoryDescriptor *s = OSDynamicCast(IOSubMemoryDescriptor, (OSObject *)r->handle)) {
            const uint64_t off = (uint64_t)((uint8_t *)r->kva - fPoolKva), len = s->getLength();
            if (!fPoolRange || (uint8_t *)r->kva < fPoolKva || off + len > fPoolBytes) return kIOReturnBadArgument;
            OSAddAtomic64(-(SInt64)len, &fVramBytes);
            fPoolRange->deallocate(off, len);
            s->release();
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = OSDynamicCast(IOBufferMemoryDescriptor, (OSObject *)r->handle);
        if (!b) return kIOReturnBadArgument;
        OSAddAtomic64(-(SInt64)b->getLength(), &fVramBytes);
        b->complete(); b->release();
        return kIOReturnSuccess;
    }
    IOReturn rmCall(const OSSymbol *fn, void *p1) {
        if (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES)) {
            NVRMRmHandles *h = (NVRMRmHandles *)p1;
            if (!h || h->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
            h->kapiDevice = this; h->hClient = 0x50480001; h->hDevice = 0x50480002; h->hSubDevice = 0x50480003;
            return kIOReturnSuccess;
        }
        NVRMGpuVaRequest *g = (NVRMGpuVaRequest *)p1;
        if (!g || g->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
        if (fn->isEqualTo(NVRM_GPUVA_FN_ALLOC)) {
            const uint64_t len = round_page_64(g->size);
            uint64_t align = g->align > PAGE_SIZE ? g->align : PAGE_SIZE;
            if (align & (align - 1)) align = PAGE_SIZE;
            IORangeScalar off = 0;
            if (!fVa || !len || !fVa->allocate(len, &off, align)) { g->status = 1; return kIOReturnNoSpace; }
            g->gpuva = kVaBase + off; g->hVirt = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_MAP)) {   // nothing to map: no GPU work reaches these surfaces
            g->hMemory = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_FREE)) {
            if (!(g->flags & NVRM_GPUVA_FLAG_UNMAP_ONLY) && fVa && g->gpuva >= kVaBase && g->gpuva - kVaBase < kVaSize)
                fVa->deallocate(g->gpuva - kVaBase, round_page_64(g->size));
            g->status = 0;
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }

    int computeVblEnMask() const {
        int mask = 0;
        for (int i = 0; i < 4; i++) {
            if (__atomic_load_n(&fVbl[i].proc, __ATOMIC_ACQUIRE) &&
                __atomic_load_n(&fVbl[i].enabled, __ATOMIC_ACQUIRE))
                mask |= (1 << i);
        }
        return mask;
    }

    bool needsVblTick(bool dark) const {
        if (!__atomic_load_n(&gVblOnDemand, __ATOMIC_ACQUIRE)) return true;
        if (computeVblEnMask() != 0) return true;
        if (__atomic_load_n(&gPhxVsyncPending, __ATOMIC_ACQUIRE) != 0) return true;
        if (!dark && gDrrEnable && !__atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE)) return true;
        return false;
    }

public:
    void kickVblTimer(bool forceReschedule = false) {
        if (fStopping || !fVblTimer) return;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        const bool wasStopped = (__atomic_exchange_n(&fVblArmed, 1, __ATOMIC_ACQ_REL) == 0);
        const bool wasSlow = (__atomic_exchange_n(&fVblSlowWait, 0, __ATOMIC_ACQ_REL) != 0);
        if (wasStopped || wasSlow || forceReschedule) {
            OSAddAtomic64(1, &gVblKicks);
            const uint64_t now = mach_absolute_time();
            uint64_t delay;
            const uint64_t delayNs = (wasStopped || wasSlow) ? 1000000ull : __atomic_load_n(&fFrameNs, __ATOMIC_ACQUIRE);
            nanoseconds_to_absolutetime(delayNs, &delay);
            const uint64_t next = now + delay;
            __atomic_store_n(&fVblNext, next, __ATOMIC_RELEASE);
            thread_call_enter_delayed(fVblTimer, next);
        }
    }

private:
    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        PhxAMDFB *me = (PhxAMDFB *)p0;
        if (me->fStopping) return;
        const bool dark = me->fBlDark;
        const uint64_t at = mach_absolute_time(), due = __atomic_load_n(&me->fVblNext, __ATOMIC_ACQUIRE);
        uint64_t near; nanoseconds_to_absolutetime(50000, &near);
        const uint64_t lastPres = __atomic_load_n(&gPhxLastPresentAbs, __ATOMIC_ACQUIRE);
        int idleMs = gDrrIdleMs;
        if (idleMs < 50) idleMs = 50;
        else if (idleMs > 5000) idleMs = 5000;
        uint64_t idleAbs = 0;
        nanoseconds_to_absolutetime((uint64_t)idleMs * 1000000ull, &idleAbs);
        const bool active = !dark && (lastPres != 0) && (at >= lastPres) && ((at - lastPres) < idleAbs);
        const bool useStaged = !dark && gVblStaged && (active || !gVblIdleCoalesce);
        if (useStaged && due > at + near) { thread_call_enter_delayed(me->fVblTimer, due); return; }   // an early stage
        if (!dark && due && at > due) {
            uint64_t ns; absolutetime_to_nanoseconds(at - due, &ns);
            const SInt64 us = (SInt64)(ns / 1000);
            OSAddAtomic64(us, &gVblLateUsSum);
            if (us > gVblLateUsMax) gVblLateUsMax = us;
        }
        OSAddAtomic64(1, &gVblN);
        gPhxVblLastAbs = due ? due : at;   // the vblank this tick stands for
        // Clear pending vsync BEFORE incrementing gPhxVblSeq so any concurrent performTransaction()
        // that snapshots the new gPhxVblSeq sets gPhxVsyncPending = 1 AFTER this clear.
        __atomic_store_n(&gPhxVsyncPending, 0, __ATOMIC_RELEASE);
        __atomic_add_fetch(&gPhxVblSeq, 1, __ATOMIC_RELEASE);
        const bool onDemand = __atomic_load_n(&gVblOnDemand, __ATOMIC_ACQUIRE) != 0;
        int enMask = 0;
        for (int i = 0; i < 4; i++) {
            const Irq &q = me->fVbl[i];
            const IOFBInterruptProc proc = __atomic_load_n(&q.proc, __ATOMIC_ACQUIRE);
            if (!proc) continue;
            const bool en = __atomic_load_n(&q.enabled, __ATOMIC_ACQUIRE) != 0;
            if (en) enMask |= (1 << i);
            if (!onDemand || en) proc(q.target, q.ref);
        }
        __atomic_store_n(&gVblEnMask, enMask, __ATOMIC_RELEASE);
        if (!dark && gDrrEnable) me->drrUpdateFromTick(active);
        if (me->fStopping) return;

        // Demand-driven VBL: stop ticking when all VBL slots are disabled and no vsync swap is pending.
        if (onDemand && enMask == 0 && __atomic_load_n(&gPhxVsyncPending, __ATOMIC_ACQUIRE) == 0) {
            // If DRR is still at active Hz waiting for idleMs, arm ONE single-shot timer to drop to min_hz first.
            if (!dark && gDrrEnable && !__atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&me->fVblSlowWait, 1, __ATOMIC_SEQ_CST);
                if (me->computeVblEnMask() == 0 && __atomic_load_n(&gPhxVsyncPending, __ATOMIC_ACQUIRE) == 0) {
                    const uint64_t now = mach_absolute_time();
                    uint64_t target = (lastPres != 0) ? (lastPres + idleAbs + near) : (now + idleAbs);
                    uint64_t minStep; nanoseconds_to_absolutetime(__atomic_load_n(&me->fFrameNs, __ATOMIC_ACQUIRE), &minStep);
                    if (target < now + minStep) target = now + minStep;
                    __atomic_store_n(&me->fVblNext, target, __ATOMIC_RELEASE);
                    thread_call_enter_delayed(me->fVblTimer, target);
                    return;
                }
                __atomic_store_n(&me->fVblSlowWait, 0, __ATOMIC_RELEASE);
            } else {
                // Race-free Dekker stop: clear fVblArmed = 0 with SEQ_CST, then re-check needsVblTick().
                __atomic_store_n(&me->fVblSlowWait, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&me->fVblArmed, 0, __ATOMIC_SEQ_CST);
                if (!me->needsVblTick(me->fBlDark)) {
                    OSAddAtomic64(1, &gVblStops);
                    return;
                }
                if (__atomic_exchange_n(&me->fVblArmed, 1, __ATOMIC_ACQ_REL) != 0)
                    return;   // concurrent kicker already re-armed fVblTimer
            }
        }

        // While display is asleep (fBlDark) and a VBL slot is still enabled, keep a 2 Hz VBL heartbeat instead of
        // stopping completely: IOAcceleratorFamily2 / CoreDisplay power-down flushes arrive up to ~15 s after
        // displayPower(false) and deadlock WindowServer forever if VBL callbacks stop firing (b55302b regression).
        // On a static awake desktop where Slot 0 (IOFramebuffer) is disabled and only Slot 1 (IOAccelDisplayPipe)
        // stays armed, slow-pace VBL to debug.phxfb_vbl_slot1_idle_hz (default 2 Hz) once DRR is idle; any present
        // or Slot 0 re-enable wakes the timer within 1 ms via kickVblTimer().
        const bool nowDark = me->fBlDark;
        const int s1Hz = __atomic_load_n(&gVblSlot1IdleHz, __ATOMIC_ACQUIRE);
        const bool slot1IdleSlow = !nowDark && onDemand && s1Hz >= 1 && s1Hz <= 10
            && (enMask != 0) && ((enMask & 1) == 0)
            && __atomic_load_n(&gPhxVsyncPending, __ATOMIC_ACQUIRE) == 0
            && (!gDrrEnable || __atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE) != 0)
            && !active;
        bool slow = nowDark || slot1IdleSlow;
        uint64_t periodNs = nowDark ? 500000000ull
                          : slot1IdleSlow ? (1000000000ull / (uint64_t)s1Hz)
                          : __atomic_load_n(&me->fFrameNs, __ATOMIC_ACQUIRE);
        __atomic_store_n(&me->fVblSlowWait, slow ? 1 : 0, __ATOMIC_SEQ_CST);
        if (slot1IdleSlow &&
            ((me->computeVblEnMask() & 1) != 0 || __atomic_load_n(&gPhxVsyncPending, __ATOMIC_ACQUIRE) != 0)) {
            slow = false;
            periodNs = __atomic_load_n(&me->fFrameNs, __ATOMIC_ACQUIRE);
            __atomic_store_n(&me->fVblSlowWait, 0, __ATOMIC_RELEASE);
        }
        uint64_t period; nanoseconds_to_absolutetime(periodNs, &period);
        const uint64_t now = mach_absolute_time();
        const uint64_t prevNext = __atomic_load_n(&me->fVblNext, __ATOMIC_ACQUIRE);
        const uint64_t next = (!slow && prevNext && prevNext + period > now) ? prevNext + period : now + period;
        __atomic_store_n(&me->fVblNext, next, __ATOMIC_RELEASE);
        uint64_t lead; nanoseconds_to_absolutetime(1500000, &lead);
        thread_call_enter_delayed(me->fVblTimer, (!slow && useStaged && next > lead) ? next - lead : next);
        if (slow) {
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (__atomic_load_n(&me->fVblSlowWait, __ATOMIC_ACQUIRE) == 0) {
                // Concurrent kickVblTimer() cleared fVblSlowWait while we were arming the slow deadline;
                // ensure the wakeup stays at 1 ms rather than waiting out the slow period.
                uint64_t fastDelay; nanoseconds_to_absolutetime(1000000ull, &fastDelay);
                const uint64_t fastNext = mach_absolute_time() + fastDelay;
                __atomic_store_n(&me->fVblNext, fastNext, __ATOMIC_RELEASE);
                thread_call_enter_delayed(me->fVblTimer, fastNext);
            }
        }
    }

    // DCN 3.1.4 AUX0 DPCD helper (segment 2 base 0x34c0 + 0x1f50 = 0x5410)
    int auxXfer(int cmd, uint32_t addr, uint8_t *data, unsigned len) {
        if (!fMmio || fMmio->getLength() < 0x5420u * 4) return -1;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        constexpr uint32_t kAux = 0x34c0 + 0x1f50;
        for (int retry = 0; retry < 8; retry++) {
            r[kAux + 2] = r[kAux + 2] | (1u << 16);   // ARB_CONTROL request
            if (((r[kAux + 2] >> 2) & 3u) != 1u) return -1;
            r[kAux + 3] = r[kAux + 3] | 2u;           // clear SW_DONE
            for (int i = 0; i < 100 && (r[kAux + 4] & 1u); i++) IODelay(100);
            uint8_t req[20];
            unsigned n = 0;
            req[n++] = (uint8_t)(((uint32_t)cmd << 4) | ((addr >> 16) & 0xfu));
            req[n++] = (uint8_t)(addr >> 8);
            req[n++] = (uint8_t)addr;
            req[n++] = (uint8_t)(len - 1);
            if (cmd == 8 && len > 0) {
                for (unsigned i = 0; i < len && i < 16; i++) req[n++] = data[i];
            }
            r[kAux + 1] = (r[kAux + 1] & ~((0x1fu << 16) | (0xfu << 4))) | (n << 16);
            for (unsigned i = 0; i < n; i++)
                r[kAux + 6] = 0x80000000u | (i << 16) | ((uint32_t)req[i] << 8);
            r[kAux + 1] = r[kAux + 1] | 1u;           // GO
            uint32_t st = 0;
            for (int i = 0; i < 500 && !((st = r[kAux + 4]) & 1u); i++) IODelay(100);
            int ret = -1;
            if ((st & 1u) && !(st & 0x80u) && !(st & 0x7f7f00u)) {
                unsigned got = (st >> 24) & 0x1fu;
                r[kAux + 6] = 0x80000000u | 1u;       // RW=read, index=0
                uint8_t reply = (uint8_t)(r[kAux + 6] >> 8);
                uint8_t rcode = (reply >> 4) & 0xfu;
                if (rcode == 0) {
                    ret = got ? (int)got - 1 : 0;
                    if (cmd == 9) {
                        for (int i = 0; i < ret && i < (int)len; i++) data[i] = (uint8_t)(r[kAux + 6] >> 8);
                    }
                } else if ((rcode & 2u) || (rcode & 8u)) {
                    ret = -2;
                } else {
                    ret = -3;
                }
            }
            r[kAux + 3] = r[kAux + 3] | 2u;
            r[kAux + 2] = r[kAux + 2] | (1u << 17);   // ARB release
            if (ret != -2) return ret;
            IODelay(1000);
        }
        return -2;
    }

    bool vbiosSmc(uint32_t msg, uint32_t arg, uint32_t *outArg = nullptr) {
        if (!fMmio || fMmio->getLength() < 0x16300u * 4) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        constexpr uint32_t kMsg = 0x16283u, kArg = 0x16293u, kResp = 0x1629bu;
        uint32_t st = 0;
        for (int i = 0; i < 20000 && (st = r[kResp]) == 0; i++) IODelay(10);
        if (st == 0) return false;
        r[kResp] = 0;
        r[kArg] = arg;
        r[kMsg] = msg;
        for (int i = 0; i < 20000 && (st = r[kResp]) == 0; i++) IODelay(10);
        if (st == 0xFFu) r[kResp] = 1u;
        if (outArg) *outArg = r[kArg];
        return st == 1u;
    }

    void drrApplyTargetLocked(uint32_t targetMilliHz, bool idleState) {
        if (!fMmio || !fVTotal || !fBaseMaxMilliHz) return;
        if (targetMilliHz > fBaseMaxMilliHz) targetMilliHz = fBaseMaxMilliHz;
        if (targetMilliHz < 30000u) targetMilliHz = 30000u;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        uint64_t vt = ((uint64_t)fVTotal * fBaseMaxMilliHz + (targetMilliHz / 2)) / targetMilliHz;
        if (vt < fVTotal) vt = fVTotal;
        if (vt > 8192u) vt = 8192u;
        if (vt <= fVTotal) {
            r[0x4ff3u] = 0u;
            r[0x4ff0u] = 0u;
            r[0x4ff1u] = 0u;
        } else {
            r[0x4ff0u] = (uint32_t)(vt - 1u);
            r[0x4ff1u] = (uint32_t)(vt - 1u);
            r[0x4ff3u] = 0x3u;
        }
        const uint32_t actualMilliHz = (uint32_t)(((uint64_t)fVTotal * fBaseMaxMilliHz + (vt / 2)) / vt);
        if (actualMilliHz != fCurMilliHz) {
            fCurMilliHz = actualMilliHz;
            const uint64_t frameNs = 1000000000000ull / actualMilliHz;
            uint64_t frameAbs = 0;
            nanoseconds_to_absolutetime(frameNs, &frameAbs);
            __atomic_store_n(&fFrameNs, frameNs, __ATOMIC_RELEASE);
            __atomic_store_n(&gPhxFrameAbs, frameAbs, __ATOMIC_RELEASE);
            gDrrCurHz = (int)((actualMilliHz + 500u) / 1000u);
            OSAddAtomic64(1, &gDrrTransitions);
        }
        __atomic_store_n(&gDrrInIdle, idleState ? 1 : 0, __ATOMIC_RELEASE);
    }

    uint32_t drrActiveTargetMilliHz() const {
        int mx = gDrrMaxHz;
        if (mx < 48) mx = 48;
        if (mx > 120) mx = 120;
        uint32_t want = (uint32_t)mx * 1000u;
        return want > fBaseMaxMilliHz ? fBaseMaxMilliHz : want;
    }

    uint32_t drrIdleTargetMilliHz() const {
        int mn = gDrrMinHz;
        if (mn < 30) mn = 30;
        if (mn > 120) mn = 120;
        uint32_t want = (uint32_t)mn * 1000u;
        return want > fBaseMaxMilliHz ? fBaseMaxMilliHz : want;
    }

    void drrUpdateFromTick(bool active) {
        if (!fDrrLock || !fMmio || fBlDark) return;
        const uint32_t want = active ? drrActiveTargetMilliHz() : drrIdleTargetMilliHz();
        if (want == fCurMilliHz && ((__atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE) != 0) == !active))
            return;
        if (!IOLockTryLock(fDrrLock)) return;
        if (gDrrEnable && !fBlDark)
            drrApplyTargetLocked(want, !active);
        IOLockUnlock(fDrrLock);
    }

public:
    void drrWakeImmediate() {
        if (!fDrrLock || !fMmio || fBlDark || !gDrrEnable) return;
        if (!IOLockTryLock(fDrrLock)) return;
        if (gDrrEnable && !fBlDark && __atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE))
            drrApplyTargetLocked(drrActiveTargetMilliHz(), false);
        IOLockUnlock(fDrrLock);
    }

    // The panel must ignore the stream's timing data (MSA) while V_TOTAL moves.
    void msaIgnoreLocked() {
        uint8_t b = 0;
        if (!fMsaIgnoreSet && auxXfer(9, 0x107, &b, 1) == 1) {
            fOrigDpcd107 = b;
            uint8_t nb = (uint8_t)(b | 0x80u);
            if (auxXfer(8, 0x107, &nb, 1) >= 0) fMsaIgnoreSet = true;
        }
    }

    IOReturn setDrrEnabled(bool enable) {
        if (!fDrrLock || !fMmio || !fVTotal) return kIOReturnNotReady;
        IOLockLock(fDrrLock);
        if (enable) {
            msaIgnoreLocked();
            gDrrEnable = 1;
            drrApplyTargetLocked(fBlDark ? drrIdleTargetMilliHz() : drrActiveTargetMilliHz(), fBlDark);
            PFBLOG("DRR: enabled (base=%u.%03u Hz, range=%d..%d Hz, msa_ignore=%d)",
                   fBaseMaxMilliHz / 1000, fBaseMaxMilliHz % 1000, gDrrMinHz, gDrrMaxHz, fMsaIgnoreSet ? 1 : 0);
        } else {
            gDrrEnable = 0;
            drrApplyTargetLocked(fBaseMaxMilliHz, false);
            if (fMsaIgnoreSet) {
                uint8_t orig = fOrigDpcd107;
                auxXfer(8, 0x107, &orig, 1);
                fMsaIgnoreSet = false;
            }
            PFBLOG("DRR: disabled (fixed %u.%03u Hz)", fBaseMaxMilliHz / 1000, fBaseMaxMilliHz % 1000);
        }
        IOLockUnlock(fDrrLock);
        return kIOReturnSuccess;
    }

    IOReturn setBoostHz(int hz) {
        if (!fDrrLock || !fMmio || !fHTotal || !fVTotal || fMmio->getLength() < 0x16300u * 4)
            return kIOReturnNotReady;
        if (hz != 0 && (hz < 48 || hz > 85)) return kIOReturnBadArgument;
        IOLockLock(fDrrLock);
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (!fBoostSaved) {
            fOrigDtoPhase = r[0x00141u];
            fOrigDtoModulo = r[0x00142u];
            fOrigDppParam = r[0x00159u];
            fOrigDppCtrl = r[0x00176u];
            fBoostSaved = true;
        }
        r[0x4ff3u] = 0u; r[0x4ff0u] = 0u; r[0x4ff1u] = 0u;
        if (hz == 0) {
            r[0x00141u] = fOrigDtoPhase;
            r[0x00142u] = fOrigDtoModulo;
            r[0x00159u] = fOrigDppParam;
            r[0x00176u] = fOrigDppCtrl;
            vbiosSmc(0x4u, 400u);
            vbiosSmc(0x6u, 400u);
            gDrrBoostHz = 0;
        } else {
            uint64_t pclk = (uint64_t)fHTotal * (uint64_t)fVTotal * (uint64_t)hz;
            if (pclk > 600000000ull) pclk = 600000000ull;
            uint32_t clkMhz = (uint32_t)((pclk + 999999ull) / 1000000ull) + 60u;
            if (clkMhz < 400u) clkMhz = 400u;
            if (clkMhz > 800u) clkMhz = 800u;
            if (pclk > 390000000ull) {
                vbiosSmc(0x4u, clkMhz);
                vbiosSmc(0x6u, clkMhz);
                r[0x00159u] = 0x00ff00ffu;
                r[0x00176u] = fOrigDppCtrl | 1u;
            }
            r[0x00141u] = (uint32_t)pclk;
            r[0x00142u] = 600000000u;
            if (pclk <= 390000000ull) {
                r[0x00159u] = fOrigDppParam;
                r[0x00176u] = fOrigDppCtrl;
                vbiosSmc(0x4u, 400u);
                vbiosSmc(0x6u, 400u);
            }
            gDrrBoostHz = hz;
        }
        IODelay(2000);
        IOLockUnlock(fDrrLock);
        recalibrateBase();
        return kIOReturnSuccess;
    }

    IOReturn recalibrateBase() {
        if (!fDrrLock || !fMmio) return kIOReturnNotReady;
        IOLockLock(fDrrLock);
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        const bool wasDrr = gDrrEnable != 0;
        r[0x4ff3u] = 0u; r[0x4ff0u] = 0u; r[0x4ff1u] = 0u;
        IOSleep(25);
        measureRefresh();
        fBaseMaxMilliHz = fRefreshMilliHz;
        fCurMilliHz = fRefreshMilliHz;
        gDrrCurHz = (int)((fCurMilliHz + 500u) / 1000u);
        gDrrMaxHz = gDrrCurHz;
        setProperty("PhxFBRefreshMilliHz", fRefreshMilliHz, 32);
        if (fHTotal) { setProperty("PhxFBHTotal", fHTotal, 32); setProperty("PhxFBVTotal", fVTotal, 32); }
        uint64_t frameAbs = 0;
        nanoseconds_to_absolutetime(__atomic_load_n(&fFrameNs, __ATOMIC_ACQUIRE), &frameAbs);
        __atomic_store_n(&gPhxFrameAbs, frameAbs, __ATOMIC_RELEASE);
        if (wasDrr) drrApplyTargetLocked(fBlDark ? drrIdleTargetMilliHz() : drrActiveTargetMilliHz(), fBlDark);
        IOLockUnlock(fDrrLock);
        return kIOReturnSuccess;
    }

    IOReturn setDcnUnusedPg(bool enable) {
        if (!fDrrLock || !fMmio || fMmio->getLength() < 0x5000u * 4) return kIOReturnNotReady;
        IOLockLock(fDrrLock);
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        // Linux dcn314_hwseq.c + dcn_3_1_4_sh_mask.h:
        //   DC_IP_REQUEST_CNTL (0x3555): bit 0 = IP_REQUEST_EN
        //   DOMAIN*_PG_CONFIG:           bit 0 = DOMAIN_POWER_FORCEON, bit 8 = DOMAIN_POWER_GATE
        //   DOMAIN*_PG_STATUS (cfg+1):   bits [31:30] = DOMAIN_PGFSM_PWR_STATUS (0 = ON, 2 = PG OFF)
        // Never gate Pipe 1 / DSC0..1 if ODM combine is active (ODM0_DATA_SRC_SEL 0x4f8b bits [1:0] != 0)
        const bool odmActive = (r[0x4f8bu] & 0x3u) != 0u;
        const uint32_t origReq = r[0x3555u];
        if ((origReq & 1u) == 0u) r[0x3555u] = 1u;
        // Without ODM the panel can still run on DSC0 (edp-dsc120-test.py --mode single): a DSC whose output the OPP
        // takes (DSCRMn_DSCRM_DSC_FORWARD_CONFIG bit 0, DSCRM_DSC_FORWARD_EN; in the OPP block, readable with the DSC
        // gated) is never gated. Powering on skips nothing.
        uint32_t list[6];
        unsigned cnt = 0, kept = 0;
        if (!odmActive) { list[cnt++] = 0x3544u; list[cnt++] = 0x3546u; } // HUBP1/3, DPP1/3
        for (unsigned d = odmActive ? 2u : 0u; d < 4u; d++) {
            if (enable && (r[0x4f24u + d] & 1u)) { kept |= 1u << d; continue; }
            list[cnt++] = 0x3549u + d * 2u; // DSC0..3
        }
        const uint32_t wantSts = enable ? 2u : 0u;
        unsigned ok = 0;
        for (unsigned i = 0; i < cnt; i++) {
            uint32_t cfg = r[list[i]];
            if (enable) {
                cfg &= ~0x1u;     // DOMAIN_POWER_FORCEON = 0
                cfg |= 0x100u;    // DOMAIN_POWER_GATE = 1
            } else {
                cfg &= ~0x100u;   // DOMAIN_POWER_GATE = 0
            }
            r[list[i]] = cfg;
            for (unsigned w = 0; w < 1000u; w++) {
                if (((r[list[i] + 1u] >> 30) & 3u) == wantSts) { ok++; break; }
                IODelay(1);
            }
        }
        if ((origReq & 1u) == 0u) r[0x3555u] = 0u;
        gDrrDcnPg = enable ? 1 : 0;
        PFBLOG("DCN PG: unused blocks %s (odmActive=%d, DSCs in use 0x%x, settled=%u/%u)", enable ? "gated" : "powered",
               odmActive ? 1 : 0, kept, ok, cnt);
        IOLockUnlock(fDrrLock);
        return kIOReturnSuccess;
    }

    // ---- The panel's 120 Hz mode, at boot and after a sleep that cut the power (phx_edp_dsc120.h) ----------------
private:
    struct EdpIo {
        PhxAMDFB &fb;
        volatile uint32_t *r;
        uint32_t rd(uint32_t reg) { return r[reg]; }
        // Read back like the tool's writes, and about as slow: nobody has tried this sequence faster.
        void wr(uint32_t reg, uint32_t v) { r[reg] = v; (void)r[reg]; IODelay(20); }
        void usleep(uint32_t us) { if (us >= 1000) IOSleep((us + 999) / 1000); else IODelay(us); }
        bool dpcdRead(uint32_t a, uint8_t &b) {
            for (int i = 0; i < 6; i++) { if (fb.auxXfer(9, a, &b, 1) == 1) return true; IOSleep(20); }
            return false;
        }
        bool dpcdWrite(uint32_t a, uint8_t b) {
            for (int i = 0; i < 6; i++) { if (fb.auxXfer(8, a, &b, 1) >= 0) return true; IOSleep(20); }
            return false;
        }
    };
    bool panelReady() const { return fPowerLock && fZcLock && fDrrLock && fMmio && fMmio->getLength() >= phx::EdpDsc120::kRegs * 4u; }

    PanelMode panelMode() {
        EdpIo io{*this, (volatile uint32_t *)fMmio->getVirtualAddress()};
        return { io.rd(0x4f8bu), io.rd(0x141u), phx::EdpDsc120::isOn(io) };
    }

    // fPowerLock held, no zero-copy frame on the panel
    IOReturn switchPanel(bool on) {
        IOLockLock(fZcLock);
        if (__atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE) != 0 || fZcFlipped) { IOLockUnlock(fZcLock); return kIOReturnBusy; }
        fZcHwReady = fZcSavedOrig = fZcPipeAptInit[0] = fZcPipeAptInit[1] = false;   // they depend on the number of pipes
        IOLockLock(fDrrLock);
        fBoostSaved = false;                 // the clock setBoostHz() would go back to
        gDrrBoostHz = 0;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        EdpIo io{*this, r};
        const uint64_t t0 = mach_absolute_time();
        phx::EdpStep step = phx::EdpStep::Done;
        if (on) {
            r[0x4ff3u] = 0u; r[0x4ff0u] = 0u; r[0x4ff1u] = 0u;
            step = fEdp.enter(io);
        } else {
            fEdp.leave(io);
        }
        uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        IOLockUnlock(fDrrLock);
        IOLockUnlock(fZcLock);
        const int ms = (int)(ns / 1000000ull);
        if (on) { gPanelStep = (int)step; gPanelMs = ms; }
        PFBLOG("panel: %s, step %d, %d ms", !on ? "back in the firmware's mode" : step == phx::EdpStep::Done ? "120 Hz" : "120 Hz FAILED",
               (int)step, ms);
        return step == phx::EdpStep::Done ? kIOReturnSuccess : step == phx::EdpStep::NotFirmwareMode ? kIOReturnUnsupported : kIOReturnIOError;
    }

    // The boot order is GPU first, then the panel. PhxBringup wakes on a thread of its own and takes about 0.7 s.
    void waitForGpu() {
        OSIterator *it = fPCI ? fPCI->getChildIterator(gIOServicePlane) : nullptr;
        if (!it) return;
        while (OSObject *o = it->getNextObject()) {
            IOService *svc = OSDynamicCast(IOService, o);
            if (!svc || !svc->getProperty("phx-fb-phys")) continue;
            int ms = 0;
            for (; ms < 4000 && svc->getPowerState() == 0; ms += 10) IOSleep(10);
            if (ms) PFBLOG("panel: waited %d ms for the GPU%s", ms, ms < 4000 ? "" : ", which is still asleep");
            break;
        }
        it->release();
    }

    // After a system sleep, with the display still dark. S4 cuts the display engine's and the panel's power, and the
    // firmware lights the panel in its own mode again; a sleep that was given up leaves everything as it was.
    void resyncAfterSleep() {
        if (!panelReady()) return;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        const PanelMode now = panelMode();
        if (now.dead() || fSleepMode.dead()) { PFBLOG("panel: the display engine does not answer after the sleep"); return; }
        const bool moved = now != fSleepMode;
        uint8_t b = 0;
        IOLockLock(fDrrLock);
        const bool lost = moved || (gDrrDcnPg && ((r[0x3550u] >> 30) & 3u) != 2u) ||   // DSC3 is gated in every mode
                          (fMsaIgnoreSet && auxXfer(9, 0x107, &b, 1) == 1 && !(b & 0x80u));
        IOLockUnlock(fDrrLock);
        if (!lost) return;
        PFBLOG("panel: power was cut (ODM 0x%x -> 0x%x, clock %u -> %u)", fSleepMode.odm, now.odm, fSleepMode.dto, now.dto);
        waitForGpu();
        if (fBacklight) backlightWrite(0);   // the firmware lit it
        IOLockLock(fZcLock);
        zcReleaseAllSlotsLocked();           // their page table is gone
        fZcHwReady = fZcSavedOrig = fZcPipeAptInit[0] = fZcPipeAptInit[1] = false;
        if (moved && zcReadBringupLayoutLocked() && zcReadEarliestInuse(r, 0) != fZcFbMcBase) {
            PFBLOG("panel: the firmware shows 0x%llx, not our surface", (unsigned long long)zcReadEarliestInuse(r, 0));
            fZcFlipped = true;
            zcReturnHomeLocked(false);
        }
        IOLockUnlock(fZcLock);
        if (moved && fSleepMode.dsc120 && switchPanel(true) == kIOReturnSuccess)
            OSIncrementAtomic((volatile SInt32 *)&gPanelRestores);
        else if (moved)
            recalibrateBase();               // the firmware's 48 Hz then
        if (gDrrDcnPg) setDcnUnusedPg(true);
        IOLockLock(fDrrLock);
        fMsaIgnoreSet = false;
        if (gDrrEnable) msaIgnoreLocked();
        IOLockUnlock(fDrrLock);
        fSleepMode = panelMode();
    }

public:
    bool panelIsDsc120() { return panelReady() && panelMode().dsc120; }

    // debug.phxfb_dsc120: what the boot script otherwise asks redmibook-edp-dsc120 --persist --recalibrate for
    IOReturn setDsc120(bool on) {
        if (!panelReady()) return kIOReturnNotReady;
        IOLockLock(fPowerLock);
        IOReturn kr = kIOReturnSuccess;
        if (panelMode().dsc120 != on) {
            kr = fBlDark || fPmSlept ? kIOReturnBusy : !on && !fEdp.canLeave() ? kIOReturnUnsupported : switchPanel(on);
            if (kr == kIOReturnSuccess || kr == kIOReturnIOError) {   // an I/O error: tried and undone
                if (gDrrDcnPg || (on && kr == kIOReturnSuccess)) setDcnUnusedPg(true);
                recalibrateBase();
                IOLockLock(fDrrLock);
                fMsaIgnoreSet = false;
                if (gDrrEnable) msaIgnoreLocked();
                IOLockUnlock(fDrrLock);
            }
        }
        IOLockUnlock(fPowerLock);
        return kr;
    }

    // debug.phxfb_wake_test: S4 as the display sees it, without the sleep
    IOReturn wakeTest() {
        if (!panelReady()) return kIOReturnNotReady;
        IOLockLock(fPowerLock);
        IOReturn kr = kIOReturnBusy;
        if (!fBlDark && !fPmSlept && fEdp.canLeave() && panelMode().dsc120) {
            const int before = gPanelRestores;
            displayPowerLocked(false);
            fSleepMode = panelMode();
            fPmSlept = true;
            kr = switchPanel(false);
            displayPowerLocked(true);
            fPmSlept = false;
            if (kr == kIOReturnSuccess && gPanelRestores == before) kr = kIOReturnIOError;
        }
        IOLockUnlock(fPowerLock);
        return kr;
    }

    // ---- DCN 3.1.4 Zero-Copy Flat GART Engine (Track P1) -----------------------------------------------
private:
    static inline uint64_t zcSlotVa(uint32_t slot) {
        return kDcnGartVa + (uint64_t)slot * kDcnGartSlotBytes;
    }

    bool zcReadBringupLayoutLocked() {
        if (fZcFbPhys && fZcFbMcBase && fZcFbSize && fZcAperPhys && fZcAperLen) return true;
        if (!fPCI) return false;
        OSIterator *it = fPCI->getChildIterator(gIOServicePlane);
        if (!it) return false;
        while (OSObject *o = it->getNextObject()) {
            IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
            if (!e) continue;
            OSNumber *nPhys = OSDynamicCast(OSNumber, e->getProperty("phx-fb-phys"));
            OSNumber *nMc   = OSDynamicCast(OSNumber, e->getProperty("phx-fb-mc-base"));
            OSNumber *nSz   = OSDynamicCast(OSNumber, e->getProperty("phx-fb-size"));
            OSNumber *nAp   = OSDynamicCast(OSNumber, e->getProperty("phx-fb-aper-phys"));
            OSNumber *nAl   = OSDynamicCast(OSNumber, e->getProperty("phx-fb-aper-len"));
            if (nPhys && nMc && nSz && nAp && nAl) {
                fZcFbPhys   = nPhys->unsigned64BitValue();
                fZcFbMcBase = nMc->unsigned64BitValue();
                fZcFbSize   = nSz->unsigned64BitValue();
                fZcAperPhys = nAp->unsigned64BitValue();
                fZcAperLen  = nAl->unsigned64BitValue();
                break;
            }
        }
        it->release();
        return fZcFbPhys && fZcFbMcBase && fZcFbSize && fZcAperPhys && fZcAperLen;
    }

    void zcHdpFlushLocked(volatile uint32_t *r) const {
        __asm__ __volatile__("sfence" ::: "memory");
        if (fZcPtMap) (void)*(const volatile uint32_t *)fZcPtMap->getVirtualAddress();
        const uint32_t byteOff = r[0x0E4Du]; // NBIF regBIF_BX0_REMAP_HDP_MEM_FLUSH_CNTL
        if (byteOff && (byteOff & 3u) == 0u && byteOff < fMmio->getLength())
            r[byteOff / 4u] = 0u;
    }

    bool zcProgramVmidLocked(volatile uint32_t *r, uint32_t baseReg, uint64_t ptPhys) const {
        // Exact Linux dcn20_vmid_setup: START, END, CNTL(depth=0, block_size=0), BASE_HI, BASE_LO(|1) LAST, poll bit 0.
        const uint64_t startPg = kDcnGartVa >> 12;
        const uint64_t endPg   = (kDcnGartVa + kDcnGartTotalBytes - 1ull) >> 12;
        r[baseReg + 3u] = (uint32_t)((startPg >> 32) & 0xFu);   // START_HI32
        r[baseReg + 4u] = (uint32_t)(startPg & 0xFFFFFFFFu);    // START_LO32
        r[baseReg + 5u] = (uint32_t)((endPg >> 32) & 0xFu);     // END_HI32
        r[baseReg + 6u] = (uint32_t)(endPg & 0xFFFFFFFFu);      // END_LO32
        r[baseReg + 0u] = 0u;                                   // CNTL: depth=0, block_size=0
        r[baseReg + 1u] = (uint32_t)(ptPhys >> 32);             // BASE_HI32
        r[baseReg + 2u] = (uint32_t)(ptPhys & 0xFFFFFFFFu) | 1u; // BASE_LO32 (trigger)
        for (int i = 0; i < 2000; i++) {
            if (r[baseReg + 2u] & 1u) return true;
            IODelay(5);
        }
        return false;
    }

    void zcFlushTlbLocked(volatile uint32_t *r) const {
        zcHdpFlushLocked(r);
        if (gZcMmhub) {
            // Exact Linux Phoenix MMHUB eng17 semaphore + VMID0 invalidate (regtrace L5317..L5320).
            // Safe mid-scanline: invalidates MMHUB L2 and broadcasts L1 TLB invalidation to DCN HUBPREQ
            // without disturbing active VMID0 START/END registers.
            for (int i = 0; i < 100; i++) {
                if (r[0x1A762u] & 1u) break;
                IODelay(1);
            }
            r[0x1A774u] = 0x00F80001u; // MMVM_INVALIDATE_ENG17_REQ: VMID0
            for (int i = 0; i < 1000; i++) {
                if (r[0x1A786u] & 1u) break;
                IODelay(1);
            }
            r[0x1A762u] = 0u;          // release eng17 semaphore
        } else {
            // Fallback when MMHUB is disabled: re-trigger BASE_LO only (leave START/END/CNTL untouched)
            const uint64_t ptPhys = fZcFbPhys + kDcnGartPtOff;
            r[0x3A1Bu] = (uint32_t)(ptPhys & 0xFFFFFFFFu) | 1u;
            for (int i = 0; i < 2000; i++) { if (r[0x3A1Bu] & 1u) break; IODelay(5); }
            r[0x3A84u] = (uint32_t)(ptPhys & 0xFFFFFFFFu) | 1u;
            for (int i = 0; i < 2000; i++) { if (r[0x3A84u] & 1u) break; IODelay(5); }
        }
    }

    void zcProgramPipeApertureLocked(volatile uint32_t *r, uint32_t pipe) {
        if (pipe >= 2u) return;
        const uint32_t hOff = pipe * kHubpStride;
        r[0x3AF5u + hOff] = (uint32_t)(fZcFbMcBase >> 18);
        r[0x3AF6u + hOff] = (uint32_t)((fZcFbMcBase + fZcFbSize - 1ull) >> 18);
        r[0x3B03u + hOff] = 0x00000019u; // ENABLE_L1_TLB=1, SYSTEM_ACCESS_MODE=3
        fZcPipeAptInit[pipe] = true;
    }

    bool zcInitHwLocked() {
        if (fZcHwReady) return true;
        if (!fMmio || fMmio->getLength() < 0x1A900u * 4u) { gZcState = -1; return false; }
        if (!zcReadBringupLayoutLocked()) { gZcState = -2; return false; }
        if (fZcFbSize < 0x08000000ull || fZcAperLen < kDcnGartScratchOff + 4096ull) { gZcState = -3; return false; }
        if (!fZcPtMap) {
            if (IODeviceMemory *dm = IODeviceMemory::withRange(fZcAperPhys + kDcnGartPtOff, kDcnGartPtBytes + 4096ull)) {
                fZcPtMap = dm->map(kIOMapWriteCombineCache);
                dm->release();
            }
            if (!fZcPtMap) { gZcState = -4; return false; }
        }
        // Zero 4 KiB scratch page and pre-fill all 32768 PTEs with valid local scratch page
        volatile uint32_t *scratch = (volatile uint32_t *)(fZcPtMap->getVirtualAddress() + kDcnGartPtBytes);
        for (uint32_t i = 0; i < 1024u; i++) scratch[i] = 0u;
        const uint64_t dummyPte = ((fZcFbPhys + kDcnGartScratchOff) & 0x0000FFFFFFFFF000ull) | 0x71ull;
        volatile uint64_t *pt = (volatile uint64_t *)fZcPtMap->getVirtualAddress();
        for (uint32_t i = 0; i < kDcnGartTotalPages; i++) pt[i] = dummyPte;

        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        zcHdpFlushLocked(r);

        // Save original boot HUBP0/1 and DPP0/1 format & pitch once so HOME always restores cleanly
        const bool odmActive = (r[0x4F8Bu] & 0x3u) != 0u;
        const uint32_t nPipes = odmActive ? 2u : 1u;
        if (!fZcSavedOrig) {
            for (uint32_t p = 0; p < 2u; p++) {
                const uint32_t hOff = p * kHubpStride, dOff = p * kDppStride;
                if (p == 0 || odmActive) {
                    fZcOrigSurfCfg[p] = r[0x3AA5u + hOff];
                    fZcOrigDppFmt[p]  = r[0x418Fu + dOff];
                    fZcOrigPitch[p]   = r[0x3AC7u + hOff];
                } else {
                    fZcOrigSurfCfg[p] = fZcOrigSurfCfg[0];
                    fZcOrigDppFmt[p]  = fZcOrigDppFmt[0];
                    fZcOrigPitch[p]   = fZcOrigPitch[0];
                }
            }
            fZcSavedOrig = true;
        }

        const uint64_t ptPhys = fZcFbPhys + kDcnGartPtOff;
        if (gZcMmhub) {
            // Exact Linux Phoenix MMHUB 3.0.1 flat GART init (regtrace L5155..L5320)
            const uint64_t startPg = kDcnGartVa >> 12;
            const uint64_t endPg   = (kDcnGartVa + kDcnGartTotalBytes - 1ull) >> 12;
            r[0x1A7ABu] = (uint32_t)(ptPhys & 0xFFFFF000u) | 1u;
            r[0x1A7ACu] = (uint32_t)(ptPhys >> 32);
            r[0x1A7CBu] = (uint32_t)(startPg & 0xFFFFFFFFu);
            r[0x1A7CCu] = (uint32_t)((startPg >> 32) & 0xFu);
            r[0x1A7EBu] = (uint32_t)(endPg & 0xFFFFFFFFu);
            r[0x1A7ECu] = (uint32_t)((endPg >> 32) & 0xFu);
            r[0x1A8F0u] = 0u;           // MMMC_VM_AGP_BASE
            r[0x1A8EFu] = 0x00FFFFFFu;  // MMMC_VM_AGP_BOT (> TOP disables AGP)
            r[0x1A8EEu] = 0u;           // MMMC_VM_AGP_TOP
            r[0x1A8F1u] = (uint32_t)(fZcFbMcBase >> 18);
            r[0x1A8F2u] = (uint32_t)((fZcFbMcBase + fZcFbSize - 1ull) >> 18);
            r[0x1A8D8u] = (uint32_t)((fZcFbPhys + kDcnGartScratchOff) >> 12);
            r[0x1A8D9u] = (uint32_t)((fZcFbPhys + kDcnGartScratchOff) >> 44);
            r[0x1A70Fu] = (uint32_t)((fZcFbPhys + kDcnGartScratchOff) >> 12);
            r[0x1A710u] = (uint32_t)((fZcFbPhys + kDcnGartScratchOff) >> 44);
            r[0x1A8F3u] = 0x00001859u;  // MMMC_VM_MX_L1_TLB_CNTL
            r[0x1A700u] = 0x00080E01u;  // MMVM_L2_CNTL
            r[0x1A701u] = 0x00000003u;  // MMVM_L2_CNTL2
            r[0x1A702u] = 0x80130009u;  // MMVM_L2_CNTL3
            r[0x1A718u] = 0x00000001u;  // MMVM_L2_CNTL4
            r[0x1A71Eu] = 0x00003FE0u;  // MMVM_L2_CNTL5
            r[0x1A740u] = 0x00000001u;  // MMVM_CONTEXT0_CNTL (enable, depth 0)
            r[0x1A7A9u] = 0xFFFFFFFFu;  // MMVM_INVALIDATE_ENG17_ADDR_RANGE_LO32
            r[0x1A7AAu] = 0x0000001Fu;  // MMVM_INVALIDATE_ENG17_ADDR_RANGE_HI32
        }

        // DCHUBBUB AGP off (BOT > TOP) & VMID0/VMID15 flat GART (exact Linux hubbub31_init_dchub_sys_ctx)
        r[0x3938u] = 0x00FFFFFFu; // DCN_VM_AGP_BOT
        r[0x3939u] = 0u;          // DCN_VM_AGP_TOP
        r[0x393Au] = 0u;          // DCN_VM_AGP_BASE
        if (!zcProgramVmidLocked(r, 0x3A19u, ptPhys)) { gZcState = -5; return false; }
        if (!zcProgramVmidLocked(r, 0x3A82u, ptPhys)) { gZcState = -6; return false; }

        fZcPipeAptInit[0] = fZcPipeAptInit[1] = false;
        for (uint32_t p = 0; p < nPipes; p++) zcProgramPipeApertureLocked(r, p);
        zcFlushTlbLocked(r);
        fZcHwReady = true;
        PFBLOG("ZC: DCN 3.1.4 GART ready (ptPhys=0x%llx va=0x%llx..+128M odm=%d mmhub=%d)",
               (unsigned long long)ptPhys, (unsigned long long)kDcnGartVa, odmActive ? 1 : 0, gZcMmhub);
        return true;
    }

    static inline uint64_t zcReadEarliestInuse(volatile uint32_t *r, uint32_t pipe) {
        const uint32_t hOff = pipe * kHubpStride;
        const uint32_t lo = r[0x3AE5u + hOff];
        const uint32_t hi = r[0x3AE6u + hOff] & 0xFFFFu;
        return ((uint64_t)hi << 32) | (uint64_t)lo;
    }

    bool zcAddrInUseOnAnyPipeLocked(volatile uint32_t *r, uint64_t vaLo, uint64_t vaHi) const {
        const bool odmActive = (r[0x4F8Bu] & 0x3u) != 0u;
        const uint32_t nPipes = odmActive ? 2u : 1u;
        for (uint32_t p = 0; p < nPipes; p++) {
            const uint64_t cur = zcReadEarliestInuse(r, p);
            if (cur >= vaLo && cur < vaHi) return true;
        }
        return false;
    }

    void zcProgramFlipLocked(volatile uint32_t *r, uint64_t targetVa, uint32_t pitchPxMinus1,
                             uint32_t dcnFmt, bool restoreOrig) {
        const bool odmActive = (r[0x4F8Bu] & 0x3u) != 0u;
        const uint32_t nPipes = odmActive ? 2u : 1u;
        for (uint32_t p = 0; p < nPipes; p++) {
            if (!fZcPipeAptInit[p]) zcProgramPipeApertureLocked(r, p);
        }
        // Atomic OTG0 master lock so HUBP0/DPP0 and HUBP1/DPP1 latch on the exact same VBlank
        r[0x504Au] = r[0x504Au] | 1u;
        for (uint32_t p = 0; p < nPipes; p++) {
            const uint32_t hOff = p * kHubpStride;
            const uint32_t dOff = p * kDppStride;
            if (restoreOrig && fZcSavedOrig) {
                r[0x3AA5u + hOff] = fZcOrigSurfCfg[p];
                r[0x418Fu + dOff] = fZcOrigDppFmt[p];
                r[0x3AC7u + hOff] = fZcOrigPitch[p];
            } else {
                const uint32_t curCfg = r[0x3AA5u + hOff];
                if ((curCfg & 0x7Fu) != dcnFmt) r[0x3AA5u + hOff] = (curCfg & ~0x7Fu) | dcnFmt;
                const uint32_t curDpp = r[0x418Fu + dOff];
                if ((curDpp & 0x7Fu) != dcnFmt) r[0x418Fu + dOff] = (curDpp & ~0x7Fu) | dcnFmt;
                r[0x3AC7u + hOff] = pitchPxMinus1;
            }
            r[0x3ADBu + hOff] = r[0x3ADBu + hOff] & ~1u; // VBlank flip (SURFACE_FLIP_TYPE = 0)
            r[0x3AC9u + hOff] = 0u;                      // VMID 0
            // CRITICAL: HIGH before LOW (writing LOW latches!)
            r[0x3ACBu + hOff] = (uint32_t)(targetVa >> 32);
            r[0x3ACAu + hOff] = (uint32_t)(targetVa & 0xFFFFFFFFu);
        }
        r[0x504Au] = r[0x504Au] & ~1u;
    }

    bool zcWaitFlipLatchedLocked(volatile uint32_t *r, uint64_t wantVa, unsigned maxMs) const {
        const bool odmActive = (r[0x4F8Bu] & 0x3u) != 0u;
        const uint32_t nPipes = odmActive ? 2u : 1u;
        for (unsigned ms = 0; ms <= maxMs; ms++) {
            bool allOk = true;
            for (uint32_t p = 0; p < nPipes; p++) {
                const uint32_t hOff = p * kHubpStride;
                const bool pending = (r[0x3ADBu + hOff] & 0x100u) != 0u;
                const uint64_t inuse = zcReadEarliestInuse(r, p);
                if (pending || inuse != wantVa) { allOk = false; break; }
            }
            if (allOk) return true;
            if (ms < maxMs) IOSleep(1);
        }
        return false;
    }

    void zcReleaseAllSlotsLocked() {
        const uint64_t dummyPte = ((fZcFbPhys + kDcnGartScratchOff) & 0x0000FFFFFFFFF000ull) | 0x71ull;
        volatile uint64_t *pt = fZcPtMap ? (volatile uint64_t *)fZcPtMap->getVirtualAddress() : nullptr;
        bool clearedAny = false;
        for (uint32_t i = 0; i < kDcnGartSlots; i++) {
            ZcSlot &sl = fZcSlots[i];
            if (!sl.used) continue;
            if (pt) {
                const uint32_t baseIdx = i * kDcnGartSlotPages;
                for (uint32_t p = 0; p < kDcnGartSlotPages; p++) pt[baseIdx + p] = dummyPte;
            }
            if (sl.md) { sl.md->complete(); sl.md->release(); sl.md = nullptr; }
            if (sl.surf) { sl.surf->release(); sl.surf = nullptr; }
            sl.used = false; sl.surfId = 0; sl.bytes = 0; sl.lastSeq = 0;
            clearedAny = true;
        }
        fZcCurSlot = -1; fZcPrevSlot = -1;
        if (clearedAny && fMmio && fZcHwReady)
            zcFlushTlbLocked((volatile uint32_t *)fMmio->getVirtualAddress());
    }

    void zcReturnHomeLocked(bool releaseSlots) {
        if (!fMmio) return;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        bool latched = true;
        if (fZcFlipped && fZcFbMcBase) {
            zcProgramFlipLocked(r, fZcFbMcBase, fRowBytes ? (fRowBytes / 4u - 1u) : 0u, 8u, true);
            latched = zcWaitFlipLatchedLocked(r, fZcFbMcBase, 50u);
            fZcFlipped = false;
            PFBLOG("ZC: returned HOME 0x%llx (latched=%d)", (unsigned long long)fZcFbMcBase, latched ? 1 : 0);
        }
        // Only release pinned IOSurface descriptors if hardware confirmed HOME (never DMA-after-free)
        if (releaseSlots && latched) zcReleaseAllSlotsLocked();
    }

    static void zcRevertWork(thread_call_param_t p0, thread_call_param_t) {
        PhxAMDFB *me = (PhxAMDFB *)p0;
        if (!me || me->fStopping || !me->fZcLock) return;
        IOLockLock(me->fZcLock);
        const int cur = __atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE);
        if (cur == 1 || cur == 2) {
            __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
            me->zcReturnHomeLocked(true);
            PFBLOG("ZC: auto-revert timer completed (was mode %d, flips=%lld)", cur, (long long)gZcFlips);
        }
        IOLockUnlock(me->fZcLock);
    }

public:
    IOReturn setZeroCopyMode(int mode) {
        if (mode < 0 || mode > 3) return kIOReturnBadArgument;
        if (!fZcLock || !fMmio) return kIOReturnNotReady;
        IOLockLock(fZcLock);
        fZcResumeOnWake = false;
        if (fZcRevertCall) thread_call_cancel(fZcRevertCall);
        if (mode == 0) {
            __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
            zcReturnHomeLocked(true);
            gZcState = 0;
            IOLockUnlock(fZcLock);
            return kIOReturnSuccess;
        }
        if (fBlDark) {
            IOLockUnlock(fZcLock);
            return kIOReturnNotReady;
        }
        if (!zcInitHwLocked()) {
            __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
            IOLockUnlock(fZcLock);
            return kIOReturnIOError;
        }
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (mode == 1) {
            // Mode 1: 2 s GART Loopback Self-Test (map boot framebuffer VRAM pages into Slot 0)
            __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
            zcReturnHomeLocked(true);
            const uint64_t fbBytes = (uint64_t)fRowBytes * (uint64_t)fHeight;
            const uint32_t fbPages = (uint32_t)((fbBytes + 4095ull) / 4096ull);
            if (!fbPages || fbPages > kDcnGartSlotPages) {
                gZcState = -30;
                IOLockUnlock(fZcLock);
                return kIOReturnBadArgument;
            }
            volatile uint64_t *pt = (volatile uint64_t *)fZcPtMap->getVirtualAddress();
            for (uint32_t i = 0; i < fbPages; i++)
                pt[i] = ((fZcFbPhys + (uint64_t)i * 4096ull) & 0x0000FFFFFFFFF000ull) | 0x71ull;
            zcFlushTlbLocked(r);
            const uint64_t testVa = zcSlotVa(0);
            zcProgramFlipLocked(r, testVa, fRowBytes / 4u - 1u, fZcOrigSurfCfg[0] & 0x7Fu, false);
            if (!zcWaitFlipLatchedLocked(r, testVa, 40u)) {
                gZcState = -20;
                zcProgramFlipLocked(r, fZcFbMcBase, fRowBytes / 4u - 1u, 8u, true);
                (void)zcWaitFlipLatchedLocked(r, fZcFbMcBase, 40u);
                IOLockUnlock(fZcLock);
                return kIOReturnTimeout;
            }
            fZcFlipped = true;
            gZcState = 100;
            __atomic_store_n(&gPhxZcMode, 1, __ATOMIC_RELEASE);
            if (fZcRevertCall) {
                uint64_t d; clock_interval_to_deadline(2000u, kMillisecondScale, &d);
                thread_call_enter_delayed(fZcRevertCall, d);
            }
            PFBLOG("ZC: Mode 1 loopback ACK OK on 0x%llx (%u VRAM pages); auto-revert in 2 s",
                   (unsigned long long)testVa, fbPages);
            IOLockUnlock(fZcLock);
            return kIOReturnSuccess;
        }
        // Mode 2 (5 s auto-reverting trial) or Mode 3 (continuous)
        gZcState = (mode == 2) ? 200 : 300;
        __atomic_store_n(&gPhxZcMode, mode, __ATOMIC_RELEASE);
        if (mode == 2 && fZcRevertCall) {
            uint64_t d; clock_interval_to_deadline(5000u, kMillisecondScale, &d);
            thread_call_enter_delayed(fZcRevertCall, d);
        }
        PFBLOG("ZC: Mode %d enabled (%s)", mode, mode == 2 ? "5 s auto-revert trial" : "continuous");
        IOLockUnlock(fZcLock);
        return kIOReturnSuccess;
    }

    int zcFlipSurface(OSObject *surfOwner, uint32_t surfId, IOMemoryDescriptor *md,
                      uint32_t w, uint32_t h, uint32_t pitch, uint32_t fmt, uint64_t *flipUsOut) {
        if (!fZcLock || !fMmio || !surfOwner || !md) return -1;
        const int mode = __atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE);
        if (mode < 2 || fBlDark) return -2;
        if (w != fWidth || h != fHeight || pitch < 4u * w || (pitch & 3u) != 0u) { gZcState = -30; return -30; }
        const uint64_t bytes = (uint64_t)h * (uint64_t)pitch;
        const uint32_t pages = (uint32_t)((bytes + 4095ull) / 4096ull);
        if (!pages || pages > kDcnGartSlotPages) { gZcState = -30; return -30; }
        uint32_t dcnFmt = 0;
        if (fmt == 0x42475241u) dcnFmt = 8u;       // BGRA -> ARGB8888
        else if (fmt == 0x6C313072u) dcnFmt = 10u; // l10r -> ARGB2101010
        else { gZcState = -30; return -30; }

        const uint64_t t0 = mach_absolute_time();
        IOLockLock(fZcLock);
        const int curMode = __atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE);
        if (curMode < 2 || fBlDark) { IOLockUnlock(fZcLock); return -2; }
        if (!fZcHwReady && !zcInitHwLocked()) { IOLockUnlock(fZcLock); return -3; }

        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        int slot = -1;
        for (uint32_t i = 0; i < kDcnGartSlots; i++) {
            const ZcSlot &sl = fZcSlots[i];
            if (sl.used && sl.surf == surfOwner && sl.surfId == surfId && sl.md == md && sl.bytes == bytes) {
                slot = (int)i;
                break;
            }
        }
        if (slot < 0) {
            // Find free slot first, else evict LRU slot confirmed not in use by hardware
            for (uint32_t i = 0; i < kDcnGartSlots; i++) {
                if (!fZcSlots[i].used) { slot = (int)i; break; }
            }
            if (slot < 0) {
                uint64_t bestSeq = ~0ull;
                for (uint32_t i = 0; i < kDcnGartSlots; i++) {
                    if ((int)i == fZcCurSlot || (int)i == fZcPrevSlot) continue;
                    const uint64_t sva = zcSlotVa(i);
                    if (zcAddrInUseOnAnyPipeLocked(r, sva, sva + kDcnGartSlotBytes)) continue;
                    if (fZcSlots[i].lastSeq < bestSeq) { bestSeq = fZcSlots[i].lastSeq; slot = (int)i; }
                }
            }
            if (slot < 0) {
                gZcState = -32;
                OSAddAtomic64(1, &gZcFallbacks);
                IOLockUnlock(fZcLock);
                return -32;
            }
            if (md->prepare() != kIOReturnSuccess) {
                gZcState = -31;
                OSAddAtomic64(1, &gZcFallbacks);
                IOLockUnlock(fZcLock);
                return -31;
            }
            ZcSlot &sl = fZcSlots[slot];
            if (sl.used) {
                if (sl.md) { sl.md->complete(); sl.md->release(); sl.md = nullptr; }
                if (sl.surf) { sl.surf->release(); sl.surf = nullptr; }
                sl.used = false;
            }
            volatile uint64_t *pt = (volatile uint64_t *)fZcPtMap->getVirtualAddress();
            const uint32_t baseIdx = (uint32_t)slot * kDcnGartSlotPages;
            const uint64_t sysFlags = ((uint64_t)(uint32_t)gZcPteHi << 32) | (uint64_t)(uint32_t)gZcPteLo;
            const uint64_t dummyPte = ((fZcFbPhys + kDcnGartScratchOff) & 0x0000FFFFFFFFF000ull) | 0x71ull;
            uint64_t off = 0;
            uint32_t pg = 0;
            bool ok = true;
            while (pg < pages) {
                IOByteCount segLen = 0;
                const addr64_t pa = md->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
                if (!pa || (pa & 4095ull) || segLen < 4096u) { ok = false; break; }
                uint32_t segPages = (uint32_t)(segLen / 4096u);
                if (segPages > pages - pg) segPages = pages - pg;
                for (uint32_t k = 0; k < segPages; k++) {
                    const uint64_t pagePa = pa + (uint64_t)k * 4096ull;
                    pt[baseIdx + pg + k] = (pagePa & 0x0000FFFFFFFFF000ull) | sysFlags;
                }
                pg += segPages;
                off += (uint64_t)segPages * 4096ull;
            }
            if (!ok) {
                for (uint32_t k = 0; k < kDcnGartSlotPages; k++) pt[baseIdx + k] = dummyPte;
                zcFlushTlbLocked(r);
                md->complete();
                gZcState = -31;
                OSAddAtomic64(1, &gZcFallbacks);
                IOLockUnlock(fZcLock);
                return -31;
            }
            for (uint32_t k = pages; k < kDcnGartSlotPages; k++) pt[baseIdx + k] = dummyPte;
            zcFlushTlbLocked(r);
            md->retain();
            surfOwner->retain();
            sl.used = true; sl.surfId = surfId; sl.surf = surfOwner; sl.md = md; sl.bytes = bytes;
            OSAddAtomic64(1, &gZcSlotMaps);
        }
        fZcSlots[slot].lastSeq = ++fZcSeq;
        const uint64_t targetVa = zcSlotVa((uint32_t)slot);
        zcProgramFlipLocked(r, targetVa, pitch / 4u - 1u, dcnFmt, false);
        fZcPrevSlot = fZcCurSlot;
        fZcCurSlot = slot;
        fZcFlipped = true;
        gZcState = (curMode == 2) ? 201 : 301;
        IOLockUnlock(fZcLock);

        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        const SInt64 us = (SInt64)(ns / 1000ull);
        gZcFlipUs = us;
        OSAddAtomic64(us, &gZcFlipUsSum);
        OSAddAtomic64(1, &gZcFlips);
        if (flipUsOut) *flipUsOut = (uint64_t)us;
        return 0;
    }

    void zcEnsureHome() {
        if (!fZcLock || !fZcFlipped) return;
        IOLockLock(fZcLock);
        if (fZcFlipped) zcReturnHomeLocked(false);
        IOLockUnlock(fZcLock);
    }

private:

    // The firmware lit the panel at its native refresh, which the VBL timer and the mode must report: they said 60 Hz while
    // the panel scanned at 120 (OTG frame counter: 392 frames in 3.28 s), and WindowServer composited at 60 fps (2026-10-20).
    // Read-only: OTG0's H/V totals (DCN 3.1.4: segment 2 base 0x34c0 + 0x1b2a / 0x1b2f) and its frame counter (+0x1b4c)
    // over ~2 s: a one-frame endpoint error is 0.42% at 120 Hz, versus 16.7% over 50 ms.
    void measureRefresh() {
        fPanelTimingValid = false;
        fPanelTiming = {};
        IOMemoryMap *mm = fPCI ? fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5) : nullptr;
        if (!mm || mm->getLength() < 0x5100u * 4) { OSSafeReleaseNULL(mm); PFBLOG("refresh: no MMIO view, 60 Hz assumed"); return; }
        const volatile uint32_t *r = (const volatile uint32_t *)mm->getVirtualAddress();
        const auto timingBefore = phx::readOtgTiming(r);
        const uint32_t ctl = r[0x34c0 + 0x1b41];
        if (!(ctl & 1)) {
            mm->release();
            PFBLOG("refresh: OTG0 not enabled (ctl 0x%x), 60 Hz assumed", ctl);
            return;
        }
        const uint32_t ht = r[0x34c0 + 0x1b2a] + 1, vt = r[0x34c0 + 0x1b2f] + 1;
        const uint32_t c0 = r[0x34c0 + 0x1b4c] & 0xffffff; const uint64_t t0 = mach_absolute_time();
        IOSleep(2000);
        const uint32_t c1 = r[0x34c0 + 0x1b4c] & 0xffffff; const uint64_t t1 = mach_absolute_time();
        const auto timingAfter = phx::readOtgTiming(r);
        mm->release();
        uint64_t ns; absolutetime_to_nanoseconds(t1 - t0, &ns);
        const uint32_t frames = (c1 - c0) & 0xffffff;
        if (!ns || frames < 2 || ht < 100 || vt < 100) { PFBLOG("refresh: OTG0 irregular (ctl 0x%x, %u frames), 60 Hz assumed", ctl, frames); return; }
        uint32_t mhz = (uint32_t)(((uint64_t)frames * 1000000000000ull) / ns);
        static const uint32_t kStd[] = { 48000, 50000, 60000, 75000, 85000, 90000, 100000, 120000, 144000, 165000, 240000 };
        for (uint32_t k : kStd) if (mhz > k * 49 / 50 && mhz < k * 51 / 50) { mhz = k; break; }
        if (mhz < 24000 || mhz > 360000) { PFBLOG("refresh: %u mHz measured, out of range - 60 Hz assumed", mhz); return; }
        fRefreshMilliHz = mhz; fHTotal = ht; fVTotal = vt;
        __atomic_store_n(&fFrameNs, 1000000000000ull / mhz, __ATOMIC_RELEASE);
        fPanelTimingValid = phx::decodePanelTiming(timingBefore, timingAfter, fWidth, fHeight, mhz, fPanelTiming);
        PFBLOG("refresh: OTG0 %ux%u totals, %u frames in %llu us -> %u.%03u Hz", ht, vt, frames, ns / 1000, mhz / 1000, mhz % 1000);
    }

public:
    // the backlight as 0..kBlMax of full duty; false without a running PWM
    bool backlightRead(uint32_t *level) {
        if (!fMmio || !level) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        const uint32_t pc = r[kBlPeriod], period = pc & 0xffff, bits = (pc >> 16) & 0xf, cntl = r[kBlCntl];
        const uint64_t full = bits ? ((uint64_t)0x10000 * period) >> bits : 0;
        if (!full || !(cntl >> 31)) return false;
        const uint64_t l = (uint64_t)(cntl & 0xffff) * kBlMax / full;
        *level = l > kBlMax ? kBlMax : (uint32_t)l;
        return true;
    }
    // level 0 is dark, as on a MacBook: AppleBacklightDisplay puts the panel to sleep with brightness 0
    bool backlightWrite(uint32_t level) {
        if (!fMmio) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (level > kBlMax) level = kBlMax;
        uint64_t frac = (uint64_t)level * 0x10000 / kBlMax;   // 16.16
        if (level && frac < 0x10000 / 100) frac = 0x10000 / 100;   // above dark, at least 1 % of full duty
        bool any = false;
        for (uint32_t q : kBlSeqs) {
            const uint32_t pc = r[kBlPeriod + q], period = pc & 0xffff, bits = (pc >> 16) & 0xf;
            if (!period || !bits || !(r[kBlCntl + q] >> 31)) continue;
            const uint64_t duty = frac * period;
            uint32_t cnt = (uint32_t)((duty >> bits) & 0xffff) + (uint32_t)((duty >> (bits - 1)) & 1);
            if (cnt > 0xffff) cnt = 0xffff;
            r[kBlLock + q] = r[kBlLock + q] | 0x80000000u | 1u;                 // IGNORE_MASTER_LOCK_EN, REG_LOCK
            r[kBlCntl + q] = (r[kBlCntl + q] & ~0xffffu) | cnt;                 // BL_ACTIVE_INT_FRAC_CNT
            r[kBlLock + q] = (r[kBlLock + q] | 0x80000000u) & ~1u;
            for (int i = 0; i < 100 && (r[kBlLock + q] & 0x100); i++) IODelay(100);   // REG_UPDATE_PENDING
            any = true;
        }
        if (level == 0) {
            r[kBlPwrSeq] = r[kBlPwrSeq] & ~1u;   // cut PANEL_BLON
        } else {
            r[kBlPwrSeq] = r[kBlPwrSeq] | 1u;    // enable PANEL_BLON
        }
        return any;
    }
    // Display sleep left the backlight lit over a black or torn frame (2026-10-25). Besides brightness 0, a connection
    // powered down goes dark and gets its level back on power-up; a brightness set while dark waits.
    bool fBlDark = false;
    uint32_t fBlSaved = kBlMax;
    bool backlightSet(uint32_t level) {
        if (fBlDark) { fBlSaved = level > kBlMax ? kBlMax : level; return true; }
        return backlightWrite(level);
    }
    void displayPower(bool on) {
        if (fPowerLock) IOLockLock(fPowerLock);
        displayPowerLocked(on);
        if (fPowerLock) IOLockUnlock(fPowerLock);
    }
    // The system's sleep and wake, from setPowerState() or the family's kIOPowerAttribute, whichever comes, or both.
    void systemPower(bool on) {
        if (fPowerLock) IOLockLock(fPowerLock);
        if (!on) {
            displayPowerLocked(false);
            if (!fPmSlept && panelReady()) fSleepMode = panelMode();
            fPmSlept = true;
        } else {
            // somebody turned the display on again before the power went, or before it was back: put the mode right now
            if (fPmSlept && !fBlDark && panelReady() && panelMode() != fSleepMode) {
                const uint32_t level = fBlSaved;
                displayPowerLocked(false);
                fBlSaved = level;            // not the firmware's
            }
            displayPowerLocked(true);
            if (!panelReady() || !panelMode().dead()) fPmSlept = false;
        }
        if (fPowerLock) IOLockUnlock(fPowerLock);
    }
    void displayPowerLocked(bool on) {
        if (on == !fBlDark) return;
        if (on && fPmSlept) resyncAfterSleep();
        if (!on) {
            if (fZcLock) {
                IOLockLock(fZcLock);
                const int zm = __atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE);
                if (fZcRevertCall) thread_call_cancel(fZcRevertCall);
                if (zm == 3) fZcResumeOnWake = true;
                __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
                zcReturnHomeLocked(true);
                fZcHwReady = false;
                fZcPipeAptInit[0] = fZcPipeAptInit[1] = false;
                gZcState = 0;
                IOLockUnlock(fZcLock);
            }
            if (fBacklight) {
                backlightRead(&fBlSaved);
                if (!fBlSaved) fBlSaved = kBlMax;
            }
            fBlDark = true;
            __atomic_store_n(&gPhxBacklightDark, 1, __ATOMIC_RELEASE);
            if (fBacklight) backlightWrite(0);
            if (gDrrEnable && fDrrLock) {
                IOLockLock(fDrrLock);
                if (gDrrEnable) drrApplyTargetLocked(drrIdleTargetMilliHz(), true);
                IOLockUnlock(fDrrLock);
            }
        } else {
            fBlDark = false;
            __atomic_store_n(&gPhxBacklightDark, 0, __ATOMIC_RELEASE);
            if (fZcLock) {
                IOLockLock(fZcLock);
                if (fZcResumeOnWake) {
                    fZcResumeOnWake = false;
                    gZcState = 300;
                    __atomic_store_n(&gPhxZcMode, 3, __ATOMIC_RELEASE);
                }
                IOLockUnlock(fZcLock);
            }
            if (gDrrEnable && fDrrLock) {
                IOLockLock(fDrrLock);
                if (gDrrEnable) drrApplyTargetLocked(drrActiveTargetMilliHz(), false);
                IOLockUnlock(fDrrLock);
            }
            __atomic_store_n(&fVblNext, 0, __ATOMIC_RELEASE);
            if (fBacklight) backlightWrite(fBlSaved ? fBlSaved : kBlMax);
            kickVblTimer(true);
        }
        if (fBacklight) fBacklight->setProperty("PhxDark", fBlDark);
        PFBLOG("backlight: display power %s, level %u", on ? "on" : "off", fBlSaved);
    }
    bool backlightDark() const { return fBlDark; }
    // which calls reach the panel, newest first, as the registry property PhxTrace (the brightness slider moved and no
    // brightness parameter arrived, 2026-10-25); the log does not reach the unified log
    char fTrace[16][48] = {}; unsigned fTraceN = 0;
    void trace(const char *what, uint32_t a, uint64_t v) {
        char line[48]; snprintf(line, sizeof line, "%s %c%c%c%c=0x%llx", what, (char)(a >> 24), (char)(a >> 16), (char)(a >> 8), (char)a,
                                (unsigned long long)v);
        if (fTraceN && !strcmp(line, fTrace[(fTraceN - 1) % 16])) return;   // repeats of the last call
        strlcpy(fTrace[fTraceN++ % 16], line, sizeof fTrace[0]);
        char all[16 * 48 + 16] = ""; for (unsigned i = 0; i < 16 && i < fTraceN; i++) { strlcat(all, fTrace[(fTraceN - 1 - i) % 16], sizeof all); strlcat(all, "; ", sizeof all); }
        setProperty("PhxTrace", all);
    }
    // the built-in panel is a TFT: AppleBacklightDisplay then drives it (brightness, dimming), as on a MacBook
    IOReturn getAppleSense(IOIndex idx, UInt32 *senseType, UInt32 *primary, UInt32 *extended, UInt32 *displayType) override {
        if (idx == 0) {
            if (!fBacklight) return kIOReturnUnsupported;
            if (senseType) *senseType = 0;
            if (primary) *primary = 0;
            if (extended) *extended = 0;
            if (displayType) *displayType = 2;   // kPanelTFTConnect (IOMacOSVideo.h, the NDRV headers)
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn enableController() override { return kIOReturnSuccess; }
    bool isConsoleDevice() override { return !fBeside; }
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override {
        if (aperture != kIOFBSystemAperture) return nullptr;
        return IODeviceMemory::withRange(fBase, (IOPhysicalLength)fRowBytes * fHeight);
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
    IOItemCount getDisplayModeCount() override { return 1; }
    IOReturn getDisplayModes(IODisplayModeID *modes) override { if (modes) modes[0] = 1; return kIOReturnSuccess; }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override {
        if (mode != 1 || !info) return kIOReturnBadArgument;
        bzero(info, sizeof(*info));
        info->maxDepthIndex = 0; info->nominalWidth = fWidth; info->nominalHeight = fHeight;
        info->refreshRate = (IOFixed1616)(((uint64_t)fRefreshMilliHz << 16) / 1000);
        info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag
                    | kFramebufferSupportsGammaCorrection
                    | kDisplayModeValidForHiResFlag | kDisplayModeNativeFlag;
        return kIOReturnSuccess;
    }
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override {
        if (mode != 1 || depth != 0 || aperture != kIOFBSystemAperture || !pi) return kIOReturnUnsupportedMode;
        bzero(pi, sizeof(*pi));
        pi->bytesPerRow = fRowBytes; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
        pi->componentCount = 3; pi->bitsPerComponent = 8;
        pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
        strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
        pi->activeWidth = fWidth; pi->activeHeight = fHeight;
        return kIOReturnSuccess;
    }
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { if (mode) *mode = 1; if (depth) *depth = 0; return kIOReturnSuccess; }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { return getCurrentDisplayMode(mode, depth); }
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override { return (mode == 1 && depth == 0) ? kIOReturnSuccess : kIOReturnUnsupported; }
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        if (mode != 1 || !info) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        if (fPanelTimingValid) {
            const auto &p = fPanelTiming;
            auto &t = info->detailedInfo.v2;
            t.pixelClock = p.pixelClock;
            // Unknown clock error bounds stay zero; do not enable clock-based VBL throttling.
            t.horizontalActive = p.width; t.horizontalBlanking = p.hTotal - p.width;
            t.horizontalSyncOffset = p.hSyncOffset; t.horizontalSyncPulseWidth = p.hSyncWidth;
            t.verticalActive = p.height; t.verticalBlanking = p.vTotal - p.height;
            t.verticalSyncOffset = p.vSyncOffset; t.verticalSyncPulseWidth = p.vSyncWidth;
            t.signalConfig = kIODigitalSignal;
            t.horizontalSyncConfig = p.hPositive ? kIOSyncPositivePolarity : 0;
            t.verticalSyncConfig = p.vPositive ? kIOSyncPositivePolarity : 0;
            info->flags = kIODetailedTimingValid;
        }
        return kIOReturnSuccess;
    }
    IOItemCount getConnectionCount() override { return 1; }
    bool hasDDCConnect(IOIndex) override { return false; }
    IOReturn getDDCBlock(IOIndex, UInt32, IOSelect, IOOptionBits, UInt8 *, IOByteCount *) override { return kIOReturnUnsupported; }
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) {
            for (Irq &q : fVbl) if (!q.proc) {
                q.target = target; q.ref = ref;
                __atomic_store_n(&q.enabled, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&q.proc, proc, __ATOMIC_RELEASE);
                __atomic_store_n(&gVblEnMask, computeVblEnMask(), __ATOMIC_RELEASE);
                PFBLOG("VBL handler %u: %s", (unsigned)(&q - fVbl), target ? target->getMetaClass()->getClassName() : "(no target)");
                if (iref) *iref = &q;
                kickVblTimer(false);
                return kIOReturnSuccess;
            }
            PFBLOG("VBL handler refused: all %u taken", (unsigned)(sizeof fVbl / sizeof fVbl[0]));
            return kIOReturnNoResources;
        }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref, 1 }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *iref) override {
        for (Irq &q : fVbl) if (iref == &q) {
            __atomic_store_n(&q.enabled, 0, __ATOMIC_RELEASE);
            __atomic_store_n(&q.proc, (IOFBInterruptProc)nullptr, __ATOMIC_RELEASE);
            __atomic_store_n(&gVblEnMask, computeVblEnMask(), __ATOMIC_RELEASE);
        }
        return kIOReturnSuccess;
    }
    IOReturn setInterruptState(void *iref, UInt32 state) override {
        for (Irq &q : fVbl) if (iref == &q) {
            const int32_t en = state ? 1 : 0;
            __atomic_store_n(&q.enabled, en, __ATOMIC_RELEASE);
            __atomic_store_n(&gVblEnMask, computeVblEnMask(), __ATOMIC_RELEASE);
            if (en) kickVblTimer(false);
            return kIOReturnSuccess;
        }
        return kIOReturnSuccess;
    }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) override { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    IOCommandGate *fWakeGate = nullptr;
    bool fSysSlept = false;

    void familyDidWake() {
        IOWorkLoop *wl = getWorkLoop();
        if (!fWakeGate && wl) {
            fWakeGate = IOCommandGate::commandGate(this);
            if (fWakeGate && wl->addEventSource(fWakeGate) != kIOReturnSuccess) OSSafeReleaseNULL(fWakeGate);
        }
        if (!fWakeGate) {
            PFBLOG("system wake: no command gate on workloop, delivering direct");
            deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)true);
            deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)false);
            deliverFramebufferNotification(kIOFBNotifyDidPowerOn, (void *)false);
            pagingState = true;
            return;
        }
        fWakeGate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &PhxAMDFB::familyDidWakeGated));
    }

    IOReturn familyDidWakeGated(void *, void *, void *, void *) {
        deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)true);
        deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)false);
        deliverFramebufferNotification(kIOFBNotifyDidPowerOn, (void *)false);
        pagingState = true;
        if (fWakeGate) fWakeGate->commandWakeup(&fServerConnect, false);
        PFBLOG("system wake: clients told DidWake, pagingState on, WindowServer woken");
        return kIOReturnSuccess;
    }

    // power and connection answers: acknowledge at once, never queue on the controller thread.
    // On wake, deliver DidWake, set pagingState, and wake WindowServer sleeping on fServerConnect.
    IOReturn setPowerState(unsigned long ordinal, IOService *) override {
        systemPower(ordinal != 0);
        if (ordinal) {
            if (!pagingState && fSysSlept) { fSysSlept = false; familyDidWake(); }
            else handleEvent(kIOFBNotifyDidPowerOn);
        } else {
            fSysSlept = true;
            handleEvent(kIOFBNotifyWillPowerOff);
        }
        return kIOPMAckImplied;
    }
    IOReturn setAttribute(IOSelect attribute, uintptr_t value) override {
        trace("attr", attribute, value);
        if (attribute == kIOWindowServerActiveAttribute) return kIOReturnSuccess;
        if (attribute == kIOPowerAttribute) {
            systemPower(value != 0);
            if (value) {
                if (!pagingState && fSysSlept) { fSysSlept = false; familyDidWake(); }
                else handleEvent(kIOFBNotifyDidPowerOn);
                return kIOReturnSuccess;
            }
            fSysSlept = true;
            handleEvent(kIOFBNotifyWillPowerOff);
            return kIOReturnSuccess;
        }
        return IOFramebuffer::setAttribute(attribute, value);
    }
    IOReturn getAttribute(IOSelect attribute, uintptr_t *value) override {
        if (attribute == kIOWindowServerActiveAttribute) { if (value) *value = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attribute, value);
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attribute, uintptr_t value) override {
        trace("conn", attribute, value);
        switch (attribute) {
        case kConnectionPower:
            displayPower(value != 0);
            return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags:
            return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attribute, value);
        }
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override {
        if (idx >= 2 || !value) return kIOReturnBadArgument;
        if (idx == 0) {
            switch (attr) {
            case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
            case kConnectionFlags: *value = kIOConnectionBuiltIn; return kIOReturnSuccess;
            case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
            case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
                *value = 0x00000002; return kIOReturnSuccess;
            default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
            }
        } else {
            switch (attr) {
            case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
            case kConnectionFlags: *value = 0; return kIOReturnSuccess;
            case kConnectionSupportsHLDDCSense: case kConnectionSupportsLLDDCSense:
                *value = 1; return kIOReturnSuccess;
            case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
            case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
                *value = 0x00000002; return kIOReturnSuccess;
            default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
            }
        }
    }
    IOReturn connectFlags(IOIndex connectIndex, IODisplayModeID mode, IOOptionBits *flags) override {
        if (!flags) return kIOReturnBadArgument;
        *flags = 0;
        if (connectIndex == 0 && mode == 1) {
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag
                   | kDisplayModeValidForHiResFlag | kDisplayModeNativeFlag;
        } else if (connectIndex == 1 && mode == 2) {
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        }
        return kIOReturnSuccess;
    }
    // The accelerator's display pipe asks for the scan-out: its CPU mapping (frames are copied in) and its physical
    // address in the GPU's VRAM aperture. With no address the pipe got no framebuffer resource, and IOAcceleratorFamily
    // marks a display pipe active only once one exists (init_framebuffer_resource sets +0x298): every WindowServer
    // transaction ended kIOReturnNotReady and no frame reached the panel (2026-10-20).
    // The scan-out through the carve-out, once PhxBringup has published where the carve-out sits (phx-fb-phys) and only
    // if that view holds the pixels the BAR shows. NULL (copy through the BAR) until then.
    IOMemoryMap *aliasMap() {
        if (fAliasMap || fAliasTries >= 3) return fAliasMap;
        if (!OSCompareAndSwap(0, 1, &fAliasBusy)) return nullptr;
        if (!fAliasMap && fAliasTries < 3) {
            fAliasTries++;
            uint64_t fbPhys = 0, barOff = ~0ull;
            if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
                while (OSObject *o = it->getNextObject()) {
                    IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                    OSNumber *n = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-phys")) : nullptr;
                    if (n) { fbPhys = n->unsigned64BitValue(); break; }
                }
                it->release();
            }
            for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount(); i++) {
                IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
                if (dm && fBase >= dm->getPhysicalAddress() && fBase - dm->getPhysicalAddress() < dm->getLength()) {
                    barOff = fBase - dm->getPhysicalAddress();
                    break;
                }
            }
            const uint64_t phys = fbPhys + barOff, bytes = (uint64_t)fRowBytes * fHeight;
            IOMemoryMap *m = nullptr;
            if (fbPhys && barOff != ~0ull)
                if (IODeviceMemory *dm = IODeviceMemory::withRange(phys, bytes)) { m = dm->map(kIOMapWriteCombineCache); dm->release(); }
            if (m) {
                const volatile uint32_t *a = (const volatile uint32_t *)m->getVirtualAddress();
                const volatile uint32_t *b = (const volatile uint32_t *)fSurfMap->getVirtualAddress();
                const uint64_t words = bytes / 4, step = words / 4096 ? words / 4096 : 1;
                unsigned same = 0, nz = 0, n = 0;
                for (uint64_t w = 0; w < words; w += step, n++) { const uint32_t x = a[w], y = b[w]; same += x == y; nz += y != 0; }
                PFBLOG("alias: scan-out at BAR offset 0x%llx = system RAM 0x%llx: %u of %u samples match the BAR (%u non-zero)",
                       barOff, phys, same, n, nz);
                if (same == n && nz) fAliasMap = m; else m->release();
            } else {
                PFBLOG("alias: carve-out 0x%llx, scan-out BAR offset 0x%llx: no system-RAM view, copying through the BAR", fbPhys, barOff);
            }
        }
        fAliasBusy = 0;
        return fAliasMap;
    }
    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override {
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
            NVRMVramRequest *r = (NVRMVramRequest *)p1;
            if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
            if (!fSurfMap) return kIOReturnNotReady;
            IOMemoryMap *alias = gAlias ? aliasMap() : nullptr;
            r->kva = (void *)(alias ? alias : fSurfMap)->getVirtualAddress();
            r->phys = fBase; r->actualSize = round_page_64((uint64_t)fRowBytes * fHeight);
            r->width = fWidth; r->height = fHeight; r->pitch = fRowBytes;
            return kIOReturnSuccess;
        }
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_ALLOC)) {
            return vramAlloc((NVRMVramRequest *)p1);
        }
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_FREE)) {
            return vramFree((NVRMVramRequest *)p1);
        }
        if (fn && (fn->isEqualTo("nvFlipToSurfacePure") || fn->isEqualTo(NVRM_FLIP_FN))) {
            struct NVRMFlipRequest *f = (struct NVRMFlipRequest *)p1;
            if (!f || f->version != NVRM_FLIP_ABI_VERSION) return kIOReturnBadArgument;
            const bool home = (f->flags & 1u) != 0;
            uint64_t phys = (uint64_t)fBase;
            if (!home && f->kapiMemory) {
                IOMemoryDescriptor *md = OSDynamicCast(IOMemoryDescriptor, (OSObject *)f->kapiMemory);
                if (md) phys = (uint64_t)md->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
                else return kIOReturnBadArgument;
            }
            if (fMmio) {
                volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
                const uint32_t hubpOff = 0;
                r[0x34c0 + hubpOff + 0x060b] = (uint32_t)(phys >> 32);
                r[0x34c0 + hubpOff + 0x060a] = (uint32_t)phys;
                if (!home && f->pitch >= 4) {
                    r[0x34c0 + hubpOff + 0x0607] = f->pitch / 4;
                } else {
                    r[0x34c0 + hubpOff + 0x0607] = fRowBytes / 4;
                }
            }
            f->flipResult = 0;
            return kIOReturnSuccess;
        }
        if (fn && (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES) || fn->isEqualTo(NVRM_GPUVA_FN_ALLOC) || fn->isEqualTo(NVRM_GPUVA_FN_MAP) ||
                   fn->isEqualTo(NVRM_GPUVA_FN_FREE))) {
            return rmCall(fn, p1);
        }
        return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
    }
};

OSDefineMetaClassAndStructors(PhxAMDFB, IOFramebuffer)

IOService *gPhxHDMI = nullptr;

class PhxHDMINub : public IOService {
    OSDeclareDefaultStructors(PhxHDMINub)
public:
    bool attach(IOService *provider) override { return IOService::attach(provider); }
};
OSDefineMetaClassAndStructors(PhxHDMINub, IOService)

class PhxHDMIHead : public IOFramebuffer {
    OSDeclareDefaultStructors(PhxHDMIHead)
public:
    PhxAMDFB *fPrimary = nullptr;
    IOPhysicalAddress fBase = 0;
    IOMemoryMap *fMmio = nullptr;
    IOMemoryMap *fSurfMap = nullptr;
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0;
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; };
    Irq fVbl[4] = {};
    Irq fConnect = {};

    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        PhxHDMIHead *me = (PhxHDMIHead *)p0;
        if (!me) return;
        for (const Irq &q : me->fVbl) {
            const IOFBInterruptProc proc = __atomic_load_n(&q.proc, __ATOMIC_ACQUIRE);
            if (proc) proc(q.target, q.ref);
        }
        uint64_t period; nanoseconds_to_absolutetime(16666666ull, &period);
        const uint64_t now = mach_absolute_time();
        me->fVblNext = (me->fVblNext && me->fVblNext + period > now) ? me->fVblNext + period : now + period;
        thread_call_enter_delayed(me->fVblTimer, me->fVblNext);
    }

    void enableHdmiHw() {
        if (!fMmio) return;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        r[0x34c0 + 0x218b] = 0x01000000;
        r[0x34c0 + 0x21b1] = 0x00010100;
        r[0x34c0 + 0x21b2] = 0x00000101;
        r[0x34c0 + 0x21d8] = 0x00000011;
        r[0x34c0 + 0x2094 + 0x100] = 0x00010011;
        const uint64_t phys1 = (uint64_t)fBase + 0x01000000ull;
        r[0x34c0 + 0x05c0 + 0x060b] = (uint32_t)(phys1 >> 32);
        r[0x34c0 + 0x05c0 + 0x060a] = (uint32_t)phys1;
        r[0x34c0 + 0x05c0 + 0x0607] = 1920;
    }

    bool start(IOService *provider) override {
        if (!IOFramebuffer::start(provider)) return false;
        setProperty("IOFBDependentID", 0x50485846ull << 32 | 2, 64);
        setProperty("IOFBDependentIndex", 1ull, 32);
        setProperty("IOFBGammaWidth", 8ull, 32);
        setProperty("IOFBGammaCount", 256ull, 32);
        setProperty("DisplayGammaChannels", 3ull, 32);
        setProperty("DisplayGammaEntryCount", 256ull, 32);
        setProperty("DisplayGammaEntrySize", 1ull, 32);
        setProperty("PhxFBWidth", 1920ull, 32);
        setProperty("PhxFBHeight", 1080ull, 32);
        setProperty("PhxFBRefreshMilliHz", 60000ull, 32);

        if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase + 0x01000000ull, 16ull * 1024ull * 1024ull)) {
            fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
        }
        if (!fSurfMap) {
            PFBLOG("PhxHDMIHead: failed to map scanout buffer at 0x%llx", (unsigned long long)(fBase + 0x01000000ull));
            return false;
        }
        uint32_t *pix = (uint32_t *)fSurfMap->getVirtualAddress();
        for (size_t i = 0; i < 1920 * 1080; i++) pix[i] = 0xFF102030;

        fVblTimer = thread_call_allocate(vblFire, this);
        if (fVblTimer) {
            uint64_t d; clock_interval_to_deadline(16666, kMicrosecondScale, &d);
            fVblNext = d; thread_call_enter_delayed(fVblTimer, d);
        }

        enableHdmiHw();
        registerService();
        PFBLOG("PhxHDMIHead: published 1920x1080@60Hz at phys 0x%llx", (unsigned long long)(fBase + 0x01000000ull));
        return true;
    }

    IOReturn powerStateWillChangeTo(IOPMPowerFlags, unsigned long, IOService *) override { return IOPMAckImplied; }
    IOReturn powerStateDidChangeTo(IOPMPowerFlags, unsigned long, IOService *) override { return IOPMAckImplied; }

    void stop(IOService *provider) override {
        if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
        OSSafeReleaseNULL(fSurfMap);
        IOFramebuffer::stop(provider);
    }

    bool isConsoleDevice() override { return false; }
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override {
        if (aperture != kIOFBSystemAperture) return nullptr;
        return IODeviceMemory::withRange(fBase + 0x01000000ull, 1920 * 4 * 1080);
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
    IOItemCount getDisplayModeCount() override { return 1; }
    IOReturn getDisplayModes(IODisplayModeID *modes) override { if (modes) modes[0] = 1; return kIOReturnSuccess; }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override {
        if (mode != 1 || !info) return kIOReturnBadArgument;
        bzero(info, sizeof(*info));
        info->maxDepthIndex = 0; info->nominalWidth = 1920; info->nominalHeight = 1080;
        info->refreshRate = 60 << 16;
        info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag | kFramebufferSupportsGammaCorrection;
        return kIOReturnSuccess;
    }
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override {
        if (mode != 1 || depth != 0 || aperture != kIOFBSystemAperture || !pi) return kIOReturnUnsupportedMode;
        bzero(pi, sizeof(*pi));
        pi->bytesPerRow = 1920 * 4; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
        pi->componentCount = 3; pi->bitsPerComponent = 8;
        pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
        strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
        pi->activeWidth = 1920; pi->activeHeight = 1080;
        return kIOReturnSuccess;
    }
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { if (mode) *mode = 1; if (depth) *depth = 0; return kIOReturnSuccess; }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { return getCurrentDisplayMode(mode, depth); }
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override { return (mode == 1 && depth == 0) ? kIOReturnSuccess : kIOReturnUnsupported; }
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        if (mode != 1 || !info) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        return kIOReturnSuccess;
    }
    IOItemCount getConnectionCount() override { return 1; }
    bool hasDDCConnect(IOIndex) override { return true; }
    IOReturn getDDCBlock(IOIndex idx, UInt32 block, IOSelect select, IOOptionBits options, UInt8 *data, IOByteCount *length) override {
        if (idx != 0 || block != 0 || !data || !length) return kIOReturnBadArgument;
        static const uint8_t kHdmiEdid[128] = {
            0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x1e, 0x6d, 0x55, 0x25, 0x01, 0x01, 0x01, 0x01,
            0x01, 0x20, 0x01, 0x03, 0x80, 0x35, 0x1e, 0x78, 0xea, 0xee, 0x95, 0xa3, 0x54, 0x4c, 0x99, 0x26,
            0x0f, 0x50, 0x54, 0xa5, 0x4b, 0x00, 0x71, 0x4f, 0x81, 0x80, 0x81, 0xc0, 0x01, 0x01, 0x01, 0x01,
            0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 0x58, 0x2c,
            0x45, 0x00, 0x10, 0x09, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x30, 0x4b, 0x1e,
            0x50, 0x0f, 0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x47,
            0x32, 0x35, 0x35, 0x46, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xff,
            0x00, 0x32, 0x30, 0x32, 0x36, 0x31, 0x31, 0x30, 0x39, 0x30, 0x30, 0x31, 0x0a, 0x20, 0x00, 0x68
        };
        const IOByteCount copyLen = *length < 128 ? *length : 128;
        bcopy(kHdmiEdid, data, copyLen);
        *length = copyLen;
        return kIOReturnSuccess;
    }
    IOReturn getAppleSense(IOIndex idx, UInt32 *senseType, UInt32 *primary, UInt32 *extended, UInt32 *displayType) override {
        if (senseType) *senseType = 0;
        if (primary) *primary = 6;
        if (extended) *extended = 0x22;
        if (displayType) *displayType = 20;
        return kIOReturnSuccess;
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override {
        if (!value) return kIOReturnBadArgument;
        switch (attr) {
        case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
        case kConnectionFlags: *value = 0; return kIOReturnSuccess;
        case kConnectionSupportsHLDDCSense: case kConnectionSupportsLLDDCSense: *value = 1; return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
        case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
            *value = 0x00000002; return kIOReturnSuccess;
        default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
        }
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t value) override {
        switch (attr) {
        case kConnectionPower: return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags: return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attr, value);
        }
    }
    IOReturn connectFlags(IOIndex connectIndex, IODisplayModeID mode, IOOptionBits *flags) override {
        if (!flags) return kIOReturnBadArgument;
        *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        return kIOReturnSuccess;
    }
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) {
            for (Irq &q : fVbl) if (!q.proc) {
                q.target = target; q.ref = ref; __atomic_store_n(&q.proc, proc, __ATOMIC_RELEASE);
                if (iref) *iref = &q;
                return kIOReturnSuccess;
            }
            return kIOReturnNoResources;
        }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *iref) override {
        for (Irq &q : fVbl) if (iref == &q) __atomic_store_n(&q.proc, (IOFBInterruptProc)nullptr, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    IOReturn setInterruptState(void *, UInt32) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) override { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    IOReturn setPowerState(unsigned long, IOService *) override { return kIOPMAckImplied; }
    IOReturn setAttribute(IOSelect attr, uintptr_t val) override {
        if (attr == kIOWindowServerActiveAttribute || attr == kIOPowerAttribute) return kIOReturnSuccess;
        return IOFramebuffer::setAttribute(attr, val);
    }
    IOReturn getAttribute(IOSelect attr, uintptr_t *val) override {
        if (attr == kIOWindowServerActiveAttribute) { if (val) *val = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attr, val);
    }
    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override {
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
            NVRMVramRequest *r = (NVRMVramRequest *)p1;
            if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
            if (!fSurfMap) return kIOReturnNotReady;
            r->kva = (void *)fSurfMap->getVirtualAddress();
            r->phys = fBase + 0x01000000ull;
            r->actualSize = round_page_64(1920ull * 4 * 1080);
            r->width = 1920; r->height = 1080; r->pitch = 1920 * 4;
            return kIOReturnSuccess;
        }
        if (fPrimary) return fPrimary->callPlatformFunction(fn, wait, p1, p2, p3, p4);
        return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
    }
};
OSDefineMetaClassAndStructors(PhxHDMIHead, IOFramebuffer)

static PhxAMDFB *gPhxPrimaryFB = nullptr;
static PhxHDMIHead *gPhxHDMIHead = nullptr;
static PhxHDMINub *gPhxHDMINub = nullptr;

int phxSpawnHdmi(int enable) {
    if (enable) {
        if (gPhxHDMIHead) return 0;
        if (!gPhxPrimaryFB || !gPhxPrimaryFB->fPCI) {
            PFBLOG("phxSpawnHdmi: primary FB or PCI device not ready");
            return -1;
        }

        gPhxHDMINub = new PhxHDMINub;
        if (!gPhxHDMINub) return -1;
        if (!gPhxHDMINub->init()) {
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        if (!gPhxHDMINub->attach(gPhxPrimaryFB->fPCI)) {
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        gPhxHDMINub->registerService();

        gPhxHDMIHead = new PhxHDMIHead;
        if (!gPhxHDMIHead) {
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        if (!gPhxHDMIHead->init()) {
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }

        gPhxHDMIHead->fPrimary = gPhxPrimaryFB;
        gPhxHDMIHead->fBase = gPhxPrimaryFB->fBase;
        gPhxHDMIHead->fMmio = gPhxPrimaryFB->fMmio;
        if (gPhxHDMIHead->fMmio) gPhxHDMIHead->fMmio->retain();

        if (!gPhxHDMIHead->attach(gPhxHDMINub)) {
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }

        gPhxHDMI = gPhxHDMIHead;

        if (!gPhxHDMIHead->start(gPhxHDMINub)) {
            gPhxHDMI = nullptr;
            gPhxHDMIHead->detach(gPhxHDMINub);
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            PFBLOG("phxSpawnHdmi: PhxHDMIHead start failed");
            return -1;
        }

        PFBLOG("phxSpawnHdmi: PhxHDMIHead published (1920x1080@60Hz)");
        return 0;
    } else {
        if (!gPhxHDMIHead) return 0;
        PFBLOG("phxSpawnHdmi: stopping PhxHDMIHead");
        gPhxHDMI = nullptr;
        gPhxHDMIHead->terminate(kIOServiceRequired | kIOServiceSynchronous);
        gPhxHDMIHead->release();
        gPhxHDMIHead = nullptr;
        if (gPhxHDMINub) {
            gPhxHDMINub->terminate(kIOServiceRequired | kIOServiceSynchronous);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
        }
        return 0;
    }
}

static int phxfb_hdmi_sysctl SYSCTL_HANDLER_ARGS
{
    int v = (gPhxHDMI != nullptr) ? 1 : 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    int r = phxSpawnHdmi(v);
    return r ? EIO : 0;
}

void phxDrrNotifyPresent()
{
    __atomic_store_n(&gPhxLastPresentAbs, mach_absolute_time(), __ATOMIC_RELEASE);
    if (gDrrEnable && __atomic_load_n(&gDrrInIdle, __ATOMIC_ACQUIRE) && gPhxPrimaryFB)
        gPhxPrimaryFB->drrWakeImmediate();
}

void phxVblNotifyPresent()
{
    __atomic_store_n(&gPhxVsyncPending, 1, __ATOMIC_RELEASE);
    if (gPhxPrimaryFB) gPhxPrimaryFB->kickVblTimer(false);
}

static int phxfb_vbl_ondemand_sysctl SYSCTL_HANDLER_ARGS
{
    int v = __atomic_load_n(&gVblOnDemand, __ATOMIC_ACQUIRE);
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    __atomic_store_n(&gVblOnDemand, v, __ATOMIC_RELEASE);
    if (v == 0 && gPhxPrimaryFB) gPhxPrimaryFB->kickVblTimer(true);
    return 0;
}

static int phxfb_drr_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gDrrEnable;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    return gPhxPrimaryFB->setDrrEnabled(v != 0) == kIOReturnSuccess ? 0 : EIO;
}

static int phxfb_boost_hz_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gDrrBoostHz;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && (v < 48 || v > 85)) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    return gPhxPrimaryFB->setBoostHz(v) == kIOReturnSuccess ? 0 : EIO;
}

static int phxfb_drr_recal_sysctl SYSCTL_HANDLER_ARGS
{
    int v = 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 1) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    return gPhxPrimaryFB->recalibrateBase() == kIOReturnSuccess ? 0 : EIO;
}

static int phxfb_dcn_pg_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gDrrDcnPg;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    return gPhxPrimaryFB->setDcnUnusedPg(v != 0) == kIOReturnSuccess ? 0 : EIO;
}

static int phxfb_dsc120_sysctl SYSCTL_HANDLER_ARGS
{
    if (!gPhxPrimaryFB) return ENXIO;
    int v = gPhxPrimaryFB->panelIsDsc120() ? 1 : 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    const IOReturn kr = gPhxPrimaryFB->setDsc120(v != 0);
    return kr == kIOReturnSuccess ? 0 : kr == kIOReturnBusy ? EBUSY : kr == kIOReturnUnsupported ? ENOTSUP : EIO;
}

static int phxfb_wake_test_sysctl SYSCTL_HANDLER_ARGS
{
    int v = 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 1) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    const IOReturn kr = gPhxPrimaryFB->wakeTest();
    return kr == kIOReturnSuccess ? 0 : kr == kIOReturnBusy ? EBUSY : EIO;
}

static int phxfb_zerocopy_sysctl SYSCTL_HANDLER_ARGS
{
    int v = __atomic_load_n(&gPhxZcMode, __ATOMIC_ACQUIRE);
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v < 0 || v > 3) return EINVAL;
    if (!gPhxPrimaryFB) return ENXIO;
    const IOReturn kr = gPhxPrimaryFB->setZeroCopyMode(v);
    if (kr == kIOReturnSuccess) return 0;
    if (kr == kIOReturnBadArgument) return EINVAL;
    if (kr == kIOReturnTimeout) return ETIMEDOUT;
    if (kr == kIOReturnNotReady) return EBUSY;
    return EIO;
}

int phxZcFlipSurface(IOService *fb, OSObject *surfOwner, uint32_t surfId, IOMemoryDescriptor *md,
                     uint32_t w, uint32_t h, uint32_t pitch, uint32_t fmt, uint64_t *flipUsOut)
{
    PhxAMDFB *primary = gPhxPrimaryFB;
    if (!primary || fb != primary) return -1;
    return primary->zcFlipSurface(surfOwner, surfId, md, w, h, pitch, fmt, flipUsOut);
}

void phxZcEnsureHome(IOService *fb)
{
    PhxAMDFB *primary = gPhxPrimaryFB;
    if (primary && fb == primary) primary->zcEnsureHome();
}

// The panel's brightness as a display parameter. IOGraphics looks for parameter handlers under the framebuffer, and
// takes a built-in TFT panel for a backlit one (AppleBacklightDisplay) only while a service named "backlight" exists.
class PhxBacklight : public IODisplayParameterHandler {
    OSDeclareDefaultStructors(PhxBacklight)
    PhxAMDFB *fFB = nullptr;
    uint32_t fLevel = kBlMax;
public:
    static PhxBacklight *withFramebuffer(PhxAMDFB *fb) {
        PhxBacklight *b = new PhxBacklight;
        if (b && !b->init()) OSSafeReleaseNULL(b);
        if (b) { b->fFB = fb; fb->backlightRead(&b->fLevel); }
        return b;
    }
    bool setDisplay(IODisplay *display) override {
        if (!display) return true;
        OSObject *p = display->copyProperty(gIODisplayParametersKey);
        OSDictionary *cur = OSDynamicCast(OSDictionary, p);
        OSDictionary *params = cur ? OSDictionary::withDictionary(cur) : OSDictionary::withCapacity(2);
        OSSafeReleaseNULL(p);
        if (!params) return false;
        fFB->backlightRead(&fLevel);
        IODisplay::addParameter(params, gIODisplayBrightnessKey, 0, kBlMax);
        IODisplay::setParameter(params, gIODisplayBrightnessKey, (SInt32)fLevel);
        // CoreBrightness sets the linear ones, as an Intel MacBook's framebuffer offers them: with "brightness" alone
        // the slider moved and no parameter ever reached the panel (2026-10-25)
        const OSSymbol *linear[] = { gIODisplayLinearBrightnessKey, gIODisplayUsableLinearBrightnessKey };
        for (const OSSymbol *k : linear) { IODisplay::addParameter(params, k, 0, kBlMax); IODisplay::setParameter(params, k, (SInt32)fLevel); }
        display->setProperty(gIODisplayParametersKey, params);
        params->release();
        PFBLOG("backlight: brightness parameter on %s, %u of %u", display->getName(), fLevel, kBlMax);
        return true;
    }
    // the last parameter set, in the registry: PhxAMDFB's log does not reach the unified log
    uint32_t fSets = 0;
    bool doIntegerSet(OSDictionary *, const OSSymbol *paramName, UInt32 value) override {
        setProperty("PhxLastParam", const_cast<OSSymbol *>(paramName)); setProperty("PhxLastValue", value, 32); setProperty("PhxSets", ++fSets, 32);
        fFB->trace(paramName->getCStringNoCopy(), 0x20202020, value);
        if (paramName != gIODisplayBrightnessKey && paramName != gIODisplayLinearBrightnessKey
            && paramName != gIODisplayUsableLinearBrightnessKey) return false;
        if (paramName == gIODisplayBrightnessKey && value == 0) {
            fFB->displayPower(false);
            fLevel = 0;
            setProperty("PhxDark", fFB->backlightDark());
            return true;
        } else if (paramName == gIODisplayBrightnessKey && value > 0 && fFB->backlightDark()) {
            fFB->displayPower(true);
        }
        if (!fFB->backlightSet(value)) return false;
        fLevel = value > kBlMax ? kBlMax : value;
        setProperty("PhxDark", fFB->backlightDark());
        return true;
    }
    bool doDataSet(const OSSymbol *, OSData *) override { return false; }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *d = OSDynamicCast(OSDictionary, properties);
        if (OSCollectionIterator *it = d ? OSCollectionIterator::withCollection(d) : nullptr) {
            while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) fFB->trace(k->getCStringNoCopy(), 0x2a2a2a2a, 0);
            it->release();
        }
        return kIOReturnUnsupported;
    }
    bool doUpdate() override { return true; }
};
OSDefineMetaClassAndStructors(PhxBacklight, IODisplayParameterHandler)

static IOService *phxBacklightCreate(PhxAMDFB *fb)
{
    PhxBacklight *b = PhxBacklight::withFramebuffer(fb);
    if (!b) return nullptr;
    b->setName("backlight");
    if (!b->attach(fb)) { b->release(); return nullptr; }
    b->registerService();
    return b;
}

// One boot per arming: `nvram phxfb-boot=1` lets the next start take the panel, and start removes the variable and
// commits NVRAM at once, so a boot that panics after this point comes back on the firmware framebuffer without hands.
static bool takeBootArming()
{
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return false;
    OSObject *o = opts->copyProperty("phxfb-boot");
    const bool armed = o != nullptr;
    bool stuck = false;
    OSSafeReleaseNULL(o);
    if (armed) {
        opts->removeProperty("phxfb-boot");
        // the forced commit: the throttled one (IONVRAM-SYNCNOW) left the variable in flash once, and the boot after a
        // panic took the panel again (2026-10-20)
        if (OSString *why = OSString::withCString("phxfb")) { opts->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", why); why->release(); }
        o = opts->copyProperty("phxfb-boot");
        stuck = o != nullptr;
        PFBLOG("NVRAM phxfb-boot taken (%s)", stuck ? "STILL SET: removal refused, not taking the panel" : "removed and committed");
        OSSafeReleaseNULL(o);
    }
    opts->release();
    return armed && !stuck;
}

bool PhxAMDFB::start(IOService *provider)
{
    fPCI = OSDynamicCast(IOPCIDevice, provider);
    if (!fPCI) return false;
    gPhxPrimaryFB = this;

    char arg[8];
    if (PE_parse_boot_argn("-phxfboff", arg, sizeof arg)) { PFBLOG("-phxfboff: leaving the firmware framebuffer"); return false; }
        if (!takeBootArming()) { PFBLOG("NVRAM phxfb-boot not set: leaving the firmware framebuffer this boot"); return false; }
        if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
            while (OSObject *o = it->getNextObject())
                if (o != this && OSDynamicCast(IOFramebuffer, o)) fBeside = true;
            it->release();
        }
        PE_Video v;
        bzero(&v, sizeof(v));
        IOPlatformExpert *pe = getPlatform();
        if (!pe || pe->getConsoleInfo(&v) != kIOReturnSuccess || !v.v_baseAddr || v.v_depth != 32 || !v.v_width || !v.v_height ||
            v.v_rowBytes < v.v_width * 4 || v.v_width > 16384 || v.v_height > 16384) {
            PFBLOG("no usable boot console (base 0x%lx %lux%lu depth %lu row %lu): leaving the firmware framebuffer",
                   v.v_baseAddr, v.v_width, v.v_height, v.v_depth, v.v_rowBytes);
            return false;
        }
        fWidth = (uint32_t)v.v_width; fHeight = (uint32_t)v.v_height; fRowBytes = (uint32_t)v.v_rowBytes;
        uint64_t base = v.v_baseAddr;
        if (base >= 0xFFFF800000000000ull) {
            const volatile uint32_t *con = (const volatile uint32_t *)(uintptr_t)base;
            const uint32_t probeWords = 64u * 1024u / 4u;
            uint64_t found = 0;
            for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount() && !found; i++) {
                IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
                if (!dm || dm->getLength() < (IOByteCount)fRowBytes * fHeight) continue;
                IODeviceMemory *sub = IODeviceMemory::withSubRange(dm, 0, 64u * 1024u);
                IOMemoryMap *m = sub ? sub->map(kIOMapInhibitCache) : nullptr;
                OSSafeReleaseNULL(sub);
                if (!m) continue;
                const volatile uint32_t *bar = (const volatile uint32_t *)m->getVirtualAddress();
                uint32_t same = 0, nz = 0;
                for (uint32_t w = 0; w < probeWords; w++) { const uint32_t a = con[w], b = bar[w]; same += a == b; nz += a != 0; }
                PFBLOG("BAR index %u at 0x%llx: %u of %u words match the console (%u non-zero)", i,
                       (unsigned long long)dm->getPhysicalAddress(), same, probeWords, nz);
                if (same == probeWords && nz) found = dm->getPhysicalAddress();
                m->release();
            }
            if (!found) { PFBLOG("the console surface is in none of the GPU's BARs: leaving the firmware framebuffer"); return false; }
            base = found;
        }
        base &= ~(uint64_t)PAGE_MASK;
        fBase = (IOPhysicalAddress)base;
        PFBLOG("console: %ux%u row %u depth %lu at physical 0x%llx", fWidth, fHeight, fRowBytes, v.v_depth, (unsigned long long)fBase);
        if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase, (IOPhysicalLength)32ull * 1024ull * 1024ull)) {
            fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
        }
        if (!fSurfMap) { PFBLOG("the console surface at 0x%llx would not map write-combined", (unsigned long long)fBase); return false; }

        setProperty("IOFBDependentID", 0x50485846ull << 32 | 1, 64);   // 'PHXF'
        setProperty("IOFBDependentIndex", 0ull, 32);

        fPowerLock = IOLockAlloc();
        fMmio = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
        if (fMmio && fMmio->getLength() < (kBlLock + kBlSeqs[1] + 1) * 4) OSSafeReleaseNULL(fMmio);
        uint32_t bl = 0;
        if (PE_parse_boot_argn("-phxbloff", arg, sizeof arg)) PFBLOG("backlight: -phxbloff, no brightness control");
        else if (!backlightRead(&bl)) PFBLOG("backlight: the PWM is not running (no MMIO view, or off), no brightness control");
        else if (!(fBacklight = phxBacklightCreate(this))) PFBLOG("backlight: the handler would not attach");
        else PFBLOG("backlight: PWM at %u of %u", bl, kBlMax);

        if (!IOFramebuffer::start(provider)) {
            if (fBacklight) { fBacklight->detach(this); OSSafeReleaseNULL(fBacklight); }
            OSSafeReleaseNULL(fMmio); OSSafeReleaseNULL(fSurfMap); return false;
        }

        fVa = IORangeAllocator::withRange(kVaSize - 1, PAGE_SIZE, 0, IORangeAllocator::kLocking);
        poolInit();
        setProperty("built-in", kOSBooleanTrue);
        setProperty("IOFBGammaWidth", 8ull, 32);
        setProperty("IOFBGammaCount", 256ull, 32);
        setProperty("DisplayGammaChannels", 3ull, 32);
        setProperty("DisplayGammaEntryCount", 256ull, 32);
        setProperty("DisplayGammaEntrySize", 1ull, 32);
        setProperty("PhxFBWidth", fWidth, 32); setProperty("PhxFBHeight", fHeight, 32);   // the AGDC's panel timing reads these
        fDrrLock = IOLockAlloc();
        fZcLock = IOLockAlloc();
        fZcRevertCall = thread_call_allocate(zcRevertWork, this);
        measureRefresh();
        fBaseMaxMilliHz = fRefreshMilliHz;
        fCurMilliHz = fRefreshMilliHz;
        gDrrCurHz = (int)((fCurMilliHz + 500u) / 1000u);
        gDrrMaxHz = gDrrCurHz;
        setProperty("PhxFBRefreshMilliHz", fRefreshMilliHz, 32);
        if (fHTotal) { setProperty("PhxFBHTotal", fHTotal, 32); setProperty("PhxFBVTotal", fVTotal, 32); }   // the AGDC's panel timing
        const uint64_t startFrameNs = __atomic_load_n(&fFrameNs, __ATOMIC_ACQUIRE);
        uint64_t startFrameAbs = 0;
        nanoseconds_to_absolutetime(startFrameNs, &startFrameAbs);
        __atomic_store_n(&gPhxFrameAbs, startFrameAbs, __ATOMIC_RELEASE);
        fVblTimer = thread_call_allocate(vblFire, this);
        if (fVblTimer) { uint64_t d; clock_interval_to_deadline((uint32_t)(startFrameNs / 1000), kMicrosecondScale, &d); __atomic_store_n(&fVblArmed, 1, __ATOMIC_RELEASE); __atomic_store_n(&fVblNext, d, __ATOMIC_RELEASE); thread_call_enter_delayed(fVblTimer, d); }
        static IOPMPowerState states[2] = {
            { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
            { 1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
        };
        PMinit();
        registerPowerDriver(this, states, 2);
        phxHoldInit(this, kBootHoldSec);
        phxAgdcInstall();
        if (!gAliasSysctl) { for (auto *o : kFbOids) sysctl_register_oid(o); gAliasSysctl = true; }
        PFBLOG("panel published: %ux%u row %u at 0x%llx (vbl timer %s)", fWidth, fHeight, fRowBytes,
               (unsigned long long)fBase, fVblTimer ? "running" : "MISSING");

        return true;
}

void PhxAMDFB::stop(IOService *provider)
{
    fStopping = true;
    if (gPhxPrimaryFB == this) gPhxPrimaryFB = nullptr;
    if (gPhxHDMI) {
        gPhxHDMI->terminate();
        gPhxHDMI = nullptr;
    }
    phxAgdcRemove();
    if (gAliasSysctl) { for (auto *o : kFbOids) sysctl_unregister_oid(o); gAliasSysctl = false; }
    if (fBacklight) { fBacklight->terminate(); OSSafeReleaseNULL(fBacklight); }
    if (fWakeGate) { if (IOWorkLoop *wl = getWorkLoop()) wl->removeEventSource(fWakeGate); OSSafeReleaseNULL(fWakeGate); }
    OSSafeReleaseNULL(fAliasMap);
    OSSafeReleaseNULL(fVa);
    poolFree();
    if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
    if (fZcRevertCall) { thread_call_cancel(fZcRevertCall); while (!thread_call_free(fZcRevertCall)) { thread_call_cancel(fZcRevertCall); IOSleep(5); } fZcRevertCall = nullptr; }
    if (fZcLock) {
        IOLockLock(fZcLock);
        __atomic_store_n(&gPhxZcMode, 0, __ATOMIC_RELEASE);
        zcReturnHomeLocked(true);
        OSSafeReleaseNULL(fZcPtMap);
        IOLockUnlock(fZcLock);
        IOLockFree(fZcLock);
        fZcLock = nullptr;
    }
    __atomic_store_n(&gPhxFrameAbs, 0ull, __ATOMIC_RELEASE);
    if (fDrrLock) {
        if (gDrrEnable) setDrrEnabled(false);
        IOLockFree(fDrrLock);
        fDrrLock = nullptr;
    }
    OSSafeReleaseNULL(fMmio);
    OSSafeReleaseNULL(fSurfMap);
    PMstop();
    IOFramebuffer::stop(provider);
    if (fPowerLock) { IOLockFree(fPowerLock); fPowerLock = nullptr; }
}
