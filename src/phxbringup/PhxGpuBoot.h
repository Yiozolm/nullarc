/*
 * PhxGpuBoot.h: the whole GPU bring-up of a Phoenix APU that has just had its power back, from the PSP ring to the two
 * queues PhxBringup submits to. After an S4 sleep the driver has to do this itself, before any process runs again.
 *
 * It is tools/phxctl/bringup5.sh, full.sh and mesboot.c (gart, mes, kiqsched with MC=1 CS=1 ADOPT=1 GFX=1 AG=1, as
 * phxboot.sh runs them) in one place: same register and VRAM writes in the same order, which tests/test_gpu_boot.py
 * checks against the tools themselves. What the numbers mean is explained there. Differences: the fixed 2 s after
 * EnableGfxImu is a poll of the RLC's own status, and every step whose result the scripts only printed can fail here.
 *
 * Io is the hardware (PhxBringup::BootIo, or a fake in the tests):
 *   uint32_t rd(uint32_t reg); void wr(uint32_t reg, uint32_t v);            MMIO, absolute dword offsets
 *   uint32_t vr(uint64_t off); void vw(uint64_t off, uint32_t v);            VRAM, byte offsets
 *   void bell(uint64_t byteOff, uint64_t v); void usleep(uint32_t us);
 *   void pspDestroy(); bool pspCreate(uint64_t vramOff);
 *   bool stage(uint32_t image, uint32_t fwBufOff);                           copy a firmware image into fw_buf
 *   bool psp(uint32_t cmd, const uint32_t (&words)[6]);                      false unless the PSP answered status 0
 *   bool smu(uint32_t msg, uint32_t arg);                                    false unless the SMU answered OK
 *   bool adopt(const uint64_t (&queue)[6]);                                  PhxBringup::adoptQueue()
 */
#ifndef PHX_GPU_BOOT_H
#define PHX_GPU_BOOT_H

#include <stddef.h>
#include <stdint.h>
#include "PhxNativeABI.h"
#include "../../tools/phxctl/mes_v11_api_def.h"
#include "../../tools/phxctl/csb_gfx11.h"

struct PhxBootLayout {
    uint64_t mc, phys, size;   // the carve-out: MC address, system physical address, bytes
    uint64_t aperture;         // bytes of it the CPU reaches through BAR0
    uint64_t console;          // bytes the firmware console covers from offset 0
};

// One firmware image, in the order the PSP gets them. The first is the TOC (type kPhxFwToc), staged at 0.
struct PhxFwImage {
    uint32_t type, stageOff, size;
};
static constexpr uint32_t kPhxFwToc = 0xFFFFu;
static constexpr uint32_t kPhxFwImages = 18;   // the TOC and 17 for LOAD_IP_FW

// How far the bring-up got; the value reported after a failure is the step that failed.
enum class PhxBootStep : uint32_t {
    None, Layout, PspRing, LoadToc, SetupTmr, LoadFirmware, AutoloadRlc, Smu, RlcReady, MesResources, MesStatus,
    ComputeQueue, ComputeWork, AdoptCompute, GfxQueue, GfxWork, AdoptGfx, Done
};

// Bytes from the start of VRAM to the PSP ring: a MiB above the console's last MiB, never below 17 MiB. 0 = no room.
static inline uint64_t phxPspRingOffset(uint64_t console) {
    uint64_t off = ((console + 0xFFFFFull) & ~0xFFFFFull) + 0x100000ull;
    if (off < 0x1100000ull)
        off = 0x1100000ull;
    return off + PHX_PSP_FENCE_REL + 0x1000u <= PHX_VRAM_RING_LIMIT ? off : 0;
}

static inline bool phxBootLayoutOk(const PhxBootLayout &l) {
    return l.phys && l.mc && !(l.phys & 0xFFFFFFull) && !(l.mc & 0xFFFFFFull) && l.size >= 0xC000000ull &&
           l.size <= 1ull << 40 && l.mc < 1ull << 47 && l.phys < 1ull << 47 && l.aperture >= 0xC000000ull &&
           phxPspRingOffset(l.console);
}

template <class Io>
class PhxGpuBoot {
public:
    PhxGpuBoot(Io &hardware, const PhxBootLayout &layout) : io(hardware), l(layout) {}

    // fw[0] is the TOC, then the images in loading order. sdma: false leaves SDMA halted (phxboot-no-sdma).
    PhxBootStep run(const PhxFwImage *fw, uint32_t count, bool sdma) {
        PhxBootStep failed = firmware(fw, count);
        if (failed != PhxBootStep::Done)
            return failed;
        io.wr(kDoorbellAperEn, 1);
        io.wr(seg1(0x802), 0);            // CP_MEC_CNTL: unhalt
        io.wr(seg1(0x803), 0x01000000);   // CP_ME_CNTL: unhalt
        gart();
        mesStart();
        kiqStart();
        failed = queues();
        if (failed != PhxBootStep::Done)
            return failed;
        sdmaOk = sdma && sdmaStart();
        return PhxBootStep::Done;
    }

    bool sdmaRunning() const { return sdmaOk; }

private:
    Io &io;
    const PhxBootLayout l;
    uint32_t schWptr{0};
    uint64_t schSeq{0};
    bool sdmaOk{false};

    static constexpr uint32_t seg0(uint32_t o) { return 0x1260u + o; }
    static constexpr uint32_t seg1(uint32_t o) { return 0xA000u + o; }
    uint64_t mc(uint64_t off) const { return l.mc + off; }
    static uint32_t lo(uint64_t v) { return static_cast<uint32_t>(v); }
    static uint32_t hi(uint64_t v) { return static_cast<uint32_t>(v >> 32); }

    static constexpr uint32_t kDoorbellAperEn = 0x0DE0;
    static constexpr uint32_t kCpStat = 0x21A0, kRlcBootloadStatus = 0xEE7E;
    static constexpr uint64_t kGartVa = 0x7FFF00000000ull, kGartPt = 0x2400000ull, kGartPages = 32768;
    static constexpr uint64_t kScratch = 0xF9F000ull;   // page faults and aperture misses land here
    // ring, write-back page, MQD and EOP of each queue are 4 KiB apart; the graphics queue has its own spacing
    static constexpr uint64_t kKiq = 0x2500000ull, kSch = 0x2510000ull, kCmp = 0x2540000ull;
    static constexpr uint64_t kWb = 0x1000, kMqd = 0x2000, kEop = 0x3000;
    static constexpr uint64_t kTestBuf = 0x2520000ull, kCmpFence = 0x2550000ull, kGfxFence = 0x2580000ull;
    static constexpr uint64_t kGfxRing = 0x2570000ull, kGfxWb = 0x2574000ull, kGfxMqd = 0x2575000ull, kGfxCsb = 0x2576000ull;
    static constexpr uint32_t kGfxRingDw = 2048;
    static constexpr uint64_t kSdmaRing = 0x2000000ull, kSdmaWb = 0x2001000ull;
    static constexpr uint32_t kKiqBell = 0x18, kSchBell = 0x16, kCmpBell = 6, kGfxBell = 0x116;   // dwords
    static constexpr uint32_t kBellEnable = 1u << 30;
    static constexpr uint32_t kPersistentState = 0x0BE05501u;   // PRELOAD_SIZE 0x55
    // CP_HQD_PQ_CONTROL as mesboot's mqd_build() works it out, and the value the KIQ is programmed with
    static constexpr uint32_t kPqControl = 0xD8308909u, kKiqPqControl = 0xD8308011u;

    PhxBootStep firmware(const PhxFwImage *fw, uint32_t count) {
        if (!phxBootLayoutOk(l) || count != kPhxFwImages || fw[0].type != kPhxFwToc || fw[0].stageOff)
            return PhxBootStep::Layout;
        const uint64_t ring = phxPspRingOffset(l.console), fwBuf = mc(PHX_VRAM_FWBUF_OFF);
        io.pspDestroy();
        if (!io.pspCreate(ring))
            return PhxBootStep::PspRing;
        if (!io.stage(0, 0) || !io.psp(0x20u, {lo(fwBuf), hi(fwBuf), fw[0].size, 0, 0, 0}))
            return PhxBootStep::LoadToc;
        // resp.tmr_size: a TMR smaller than what LOAD_TOC asks for makes the PSP refuse firmware later on
        const uint32_t tmrSize = io.vr(ring + PHX_PSP_CMD_REL + PHX_PSP_GFX_RESP_OFFSET + 16);
        if (tmrSize < 0x400000u || tmrSize > PHX_VRAM_TMR_CAP || (tmrSize & 0xFFFu) || PHX_VRAM_TMR_OFF + tmrSize > l.size)
            return PhxBootStep::LoadToc;
        const uint64_t tmr = mc(PHX_VRAM_TMR_OFF), tmrPhys = l.phys + PHX_VRAM_TMR_OFF;
        if (!io.psp(PHX_PSP_GFX_CMD_SETUP_TMR, {lo(tmr), hi(tmr), tmrSize, 2, lo(tmrPhys), hi(tmrPhys)}))
            return PhxBootStep::SetupTmr;
        for (uint32_t i = 1; i < count; i++) {
            const uint64_t at = fwBuf + fw[i].stageOff;
            if (!io.stage(i, fw[i].stageOff) || !io.psp(PHX_PSP_GFX_CMD_LOAD_IP_FW, {lo(at), hi(at), fw[i].size, fw[i].type, 0, 0}))
                return PhxBootStep::LoadFirmware;   // the SMU would never answer EnableGfxImu after this
        }
        if (!io.psp(PHX_PSP_GFX_CMD_AUTOLOAD_RLC, {0, 0, 0, 0, 0, 0}))
            return PhxBootStep::AutoloadRlc;
        if (!io.smu(PHX_PPSMC_GetDriverIfVersion, 0) || !io.smu(PHX_PPSMC_GetPmfwVersion, 0) || !io.smu(PHX_PPSMC_EnableGfxImu, 1))
            return PhxBootStep::Smu;
        // gfx_v11_0_wait_for_rlc_autoload_complete: BOOTLOAD_COMPLETE and an idle CP. Linux allows 100 ms.
        io.usleep(10000);
        for (int i = 0; i < 2000; i++) {
            const uint32_t boot = io.rd(kRlcBootloadStatus);
            if (boot != 0xFFFFFFFFu && (boot & 1u << 31) && io.rd(kCpStat) == 0) {
                io.usleep(20000);
                return PhxBootStep::Done;
            }
            io.usleep(1000);
        }
        return PhxBootStep::RlcReady;
    }

    void select(uint32_t me, uint32_t pipe, uint32_t queue, uint32_t vmid) {   // GRBM_GFX_CNTL
        io.wr(seg1(0x900), pipe | me << 2 | vmid << 4 | queue << 8);
    }

    void gart() {
        for (uint64_t i = 0; i < kGartPages; i++) {
            const uint64_t pte = (l.phys + i * 4096) | 0x71;   // VALID | EXEC | READ | WRITE, local memory
            io.vw(kGartPt + i * 8, lo(pte));
            io.vw(kGartPt + i * 8 + 4, hi(pte));
        }
        const uint64_t end = kGartVa + kGartPages * 4096 - 1, table = l.phys + kGartPt, scratch = l.phys + kScratch;
        io.wr(seg0(0x1713), lo(kGartVa >> 12)); io.wr(seg0(0x1714), lo(kGartVa >> 44));
        io.wr(seg0(0x1733), lo(end >> 12)); io.wr(seg0(0x1734), lo(end >> 44));
        io.wr(seg0(0x16f3), lo(table | 1)); io.wr(seg0(0x16f4), hi(table));
        io.wr(seg0(0x167c), 0); io.wr(seg0(0x167b), 0x00ffffff); io.wr(seg0(0x167a), 0);   // AGP off
        io.wr(seg0(0x167d), lo(l.mc >> 18)); io.wr(seg0(0x167e), lo((l.mc + l.size - 1) >> 18));   // system aperture
        io.wr(seg0(0x15a8), lo(scratch >> 12)); io.wr(seg0(0x15a9), lo(scratch >> 44));   // and its default page
        io.wr(seg0(0x15cb), lo(scratch >> 12)); io.wr(seg0(0x15cc), lo(scratch >> 44));   // L2 fault default page
        io.wr(seg0(0x15c5), 0x00060000); io.wr(seg0(0x15c4), 0x00000002);   // L2_PROTECTION_FAULT_CNTL2, CNTL
        io.wr(seg0(0x15ce), 0xffffffff); io.wr(seg0(0x15cf), 0x0000000f); io.wr(seg0(0x15d0), 0);   // identity aperture off
        io.wr(seg0(0x167f), 0x1859);   // GCMC_VM_MX_L1_TLB_CNTL
        io.wr(seg0(0x15bc), 0x00080e01); io.wr(seg0(0x15bd), 0x00000003); io.wr(seg0(0x15be), 0x80130009);   // GCVM_L2_CNTL..3
        io.wr(seg0(0x15d4), 0x00000001); io.wr(seg0(0x15da), 0x00003fe0);   // GCVM_L2_CNTL4, 5
        io.wr(seg0(0x1688), 0x01fffe01);   // GCVM_CONTEXT0_CNTL
        for (uint32_t e = 0; e < 18; e++) {   // every invalidation engine covers every address
            io.wr(0x292f + 2 * e, 0xffffffff);
            io.wr(0x2930 + 2 * e, 0x0000001f);
        }
        for (uint32_t c = 1; c < 16; c++) {
            io.wr(0x28e8 + c, 0x01fffe07);
            io.wr(0x2973 + 2 * c, 0); io.wr(0x2974 + 2 * c, 0);
            io.wr(0x2993 + 2 * c, 0xffffffff); io.wr(0x2994 + 2 * c, 0x0000000f);
        }
        for (uint32_t v = 0; v < 16; v++) {   // SH_MEM_CONFIG, SH_MEM_BASES
            select(0, 0, 0, v);
            io.wr(0xa9e4, 0x0000c00c);
            if (v)
                io.wr(0xa9e3, v < 8 ? 0x20001000 : 0x00010002);
        }
        select(0, 0, 0, 0);
        io.wr(seg0(0x1e1f), io.rd(seg0(0x1e1f)) | 0x8000);   // CP_DEBUG.CPG_UTCL1_ERROR_HALT_DISABLE
        io.wr(seg0(0x16ab + 17), 0x00F80001);                // invalidate through engine 17
        io.usleep(2000);
    }

    void mesStart() {
        // both doorbell ranges before any queue exists (B-75)
        io.wr(seg0(0x1dfa), kGfxBell << 2); io.wr(seg0(0x1dfb), 0x7f8);
        io.wr(seg0(0x1dfc), 0); io.wr(seg0(0x1dfd), 0x450);
        const uint64_t start = 0xFFFFFFFFF0005000ull >> 2;
        io.wr(seg1(0x2807), 1u << 16 | 1u << 17);   // CP_MES_CNTL: reset both pipes
        for (uint32_t p = 0; p < 2; p++) {
            select(3, p, 0, 0);
            io.wr(seg1(0x2800), lo(start));
            io.wr(seg1(0x289d), hi(start));
        }
        select(0, 0, 0, 0);
        io.wr(seg1(0x2807), 1u << 26 | 1u << 27);   // both active
        io.usleep(20000);   // Linux waits 0.5 ms; the scripts 2 ms and the start of the next process
    }

    void clear(uint64_t off, uint32_t dwords) {
        for (uint32_t i = 0; i < dwords; i++)
            io.vw(off + i * 4, 0);
    }

    void mqdBuild(uint64_t q, uint32_t bell) {
        const uint64_t mqd = q + kMqd, va = mc(mqd), ring = mc(q), wb = mc(q + kWb), eop = mc(q + kEop);
        clear(mqd, 512);
        const struct { uint32_t dw, v; } m[] = {
            {0, 0xC0310800}, {11, 1}, {23, 0xffffffff}, {24, 0xffffffff}, {26, 0xffffffff}, {27, 0xffffffff}, {32, 7},
            {128, lo(va) & 0xfffffffc}, {129, hi(va)}, {130, 1}, {131, 0}, {132, kPersistentState}, {135, 0},
            {136, lo(ring >> 8)}, {137, lo(ring >> 40)}, {138, 0}, {139, lo(wb) & 0xfffffffc}, {140, hi(wb) & 0xffff},
            {141, lo(wb + 16) & 0xfffffff8}, {142, hi(wb + 16) & 0xffff}, {143, bell << 2 | kBellEnable}, {145, kPqControl},
            {149, 0x00300000}, {150, 0}, {162, 0x00000100}, {165, lo(eop >> 8)}, {166, lo(eop >> 40)}, {167, 8}, {182, 0}, {183, 0}};
        for (const auto &e : m)
            io.vw(mqd + e.dw * 4, e.v);
    }

    void hqdProgram(uint32_t me, uint32_t pipe, uint64_t q, uint32_t pq, uint32_t bell) {
        const uint64_t mqd = mc(q + kMqd), ring = mc(q), wb = mc(q + kWb);
        select(me, pipe, 0, 0);
        io.wr(seg0(0x1fab), 0);
        io.wr(seg0(0x1fb3), 0); io.wr(seg0(0x1fdf), 0); io.wr(seg0(0x1fe0), 0);
        io.wr(seg0(0x1fac), 0);
        io.wr(seg0(0x1fb8), 0);
        io.wr(seg0(0x1fa9), lo(mqd) & 0xfffffffc); io.wr(seg0(0x1faa), hi(mqd));
        io.wr(seg0(0x1fcb), 0);
        io.wr(seg0(0x1fb1), lo(ring >> 8)); io.wr(seg0(0x1fb2), lo(ring >> 40));
        io.wr(seg0(0x1fb4), lo(wb) & 0xfffffffc); io.wr(seg0(0x1fb5), hi(wb) & 0xffff);
        io.wr(seg0(0x1fba), pq);
        io.wr(seg0(0x1fb6), lo(wb + 16) & 0xfffffff8); io.wr(seg0(0x1fb7), hi(wb + 16) & 0xffff);
        io.wr(seg0(0x1fb8), bell << 2 | kBellEnable);
        io.wr(seg0(0x1fad), kPersistentState);
        io.wr(seg0(0x1fab), 1);
        select(0, 0, 0, 0);
    }

    void kiqStart() {
        const uint32_t t = (io.rd(seg1(0x98a)) & 0xffffff00) | 3u << 5 | 1u << 3;   // RLC_CP_SCHEDULERS: me 3, pipe 1
        io.wr(seg1(0x98a), t);
        io.wr(seg1(0x98a), t | 0x80);
        mqdBuild(kKiq, kKiqBell);
        clear(kKiq, 1024);
        clear(kKiq + kWb, 32);
        hqdProgram(3, 1, kKiq, kKiqPqControl, kKiqBell);
    }

    // One API packet and a status query behind it on the MES scheduler's ring; true once both have been executed.
    template <class Packet>
    bool mesSubmit(Packet &p) {
        clear(kSch + kWb + 64, 4);
        p.api_status.api_completion_fence_addr = mc(kSch + kWb + 64);
        p.api_status.api_completion_fence_value = 1;
        union MESAPI__QUERY_MES_STATUS q;
        zero(q);
        q.header.type = MES_API_TYPE_SCHEDULER;
        q.header.opcode = MES_SCH_API_QUERY_SCHEDULER_STATUS;
        q.header.dwsize = API_FRAME_SIZE_IN_DWORDS;
        q.api_status.api_completion_fence_addr = mc(kSch + kWb + 32);
        q.api_status.api_completion_fence_value = ++schSeq;
        push(p);
        push(q);
        io.vw(kSch + kWb + 16, schWptr);
        io.vw(kSch + kWb + 20, 0);
        io.bell(kSchBell * 4, schWptr);
        for (int t = 0; t < 2000; t++) {
            io.usleep(1000);
            if (io.vr(kSch + kWb + 32) == lo(schSeq))
                return io.vr(kSch + kWb + 64) != 0;
        }
        return false;
    }

    template <class T>
    static void zero(T &v) { __builtin_memset(&v, 0, sizeof(v)); }

    template <class Packet>
    void push(const Packet &p) {
        uint32_t dw[sizeof(Packet) / 4];
        static_assert(sizeof(dw) == sizeof(p) && sizeof(p) == API_FRAME_SIZE_IN_DWORDS * 4, "MES packets are one API frame");
        __builtin_memcpy(dw, &p, sizeof(p));
        for (const uint32_t v : dw)
            io.vw(kSch + schWptr++ * 4, v);
    }

    PhxBootStep queues() {
        mqdBuild(kSch, kSchBell);
        clear(kSch, 1024);
        clear(kSch + kWb, 32);
        hqdProgram(3, 0, kSch, kPqControl, kSchBell);
        schWptr = 0;
        schSeq = 0;

        union MESAPI_SET_HW_RESOURCES r;
        zero(r);
        r.header.type = MES_API_TYPE_SCHEDULER;
        r.header.opcode = MES_SCH_API_SET_HW_RSRC;
        r.header.dwsize = API_FRAME_SIZE_IN_DWORDS;
        r.vmid_mask_mmhub = r.vmid_mask_gfxhub = 0xffffff00;
        r.g_sch_ctx_gpu_mc_ptr = mc(kSch + kWb + 128);
        r.query_status_fence_gpu_mc_ptr = mc(kSch + kWb + 136);
        for (int i = 0; i < 4; i++)
            r.compute_hqd_mask[i] = 0xc;
        r.gfx_hqd_mask[0] = 0xfffffffe;
        r.sdma_hqd_mask[0] = 0xfc;
        const uint32_t gc[5] = {0x1260, 0xA000, 0x2402c00, 0, 0}, mm[5] = {0x13200, 0x1a000, 0x2408800, 0, 0};
        const uint32_t oss[5] = {0x10a0, 0x240a000, 0, 0, 0};
        for (int i = 0; i < 5; i++) {
            r.gc_base[i] = gc[i];
            r.mmhub_base[i] = mm[i];
            r.osssys_base[i] = oss[i];
        }
        r.disable_reset = 1;
        r.disable_mes_log = 1;
        r.use_different_vmid_compute = 1;
        r.enable_reg_active_poll = 1;
        r.enable_level_process_quantum_check = 1;
        r.oversubscription_timer = 50;
        if (!mesSubmit(r))
            return PhxBootStep::MesResources;
        union MESAPI__QUERY_MES_STATUS q;
        zero(q);
        q.header.type = MES_API_TYPE_SCHEDULER;
        q.header.opcode = MES_SCH_API_QUERY_SCHEDULER_STATUS;
        q.header.dwsize = API_FRAME_SIZE_IN_DWORDS;
        if (!mesSubmit(q))
            return PhxBootStep::MesStatus;
        const PhxBootStep failed = computeQueue();
        return failed == PhxBootStep::Done ? gfxQueue() : failed;
    }

    bool addQueue(uint32_t bell, uint64_t mqd, uint64_t wptr, uint32_t type) {
        union MESAPI__ADD_QUEUE a;
        zero(a);
        a.header.type = MES_API_TYPE_SCHEDULER;
        a.header.opcode = MES_SCH_API_ADD_QUEUE;
        a.header.dwsize = API_FRAME_SIZE_IN_DWORDS;
        a.doorbell_offset = bell;
        a.mqd_addr = mqd;
        a.wptr_addr = wptr;
        a.queue_type = static_cast<decltype(a.queue_type)>(type);
        a.map_legacy_kq = 1;
        return mesSubmit(a);
    }

    // The packets every new queue proves itself with: a scratch register, then a dword in VRAM.
    uint32_t testWork(uint64_t ring, uint32_t at, uint32_t scratch, uint64_t target, uint32_t value) {
        const uint32_t p[] = {0xC0017900, scratch, 0xDEADBEEF, 0xC0033700, 0x00100500, lo(mc(target)), hi(mc(target)), value};
        for (const uint32_t v : p)
            io.vw(ring + at++ * 4, v);
        return at;
    }

    bool testDone(uint32_t scratchReg, uint64_t target, uint32_t value) {
        for (int i = 0; i < 500; i++) {
            io.usleep(1000);
            if (io.rd(scratchReg) == 0xDEADBEEF && io.vr(target) == value)
                return true;
        }
        return false;
    }

    PhxBootStep computeQueue() {
        clear(kCmp, 1024);
        clear(kCmp + kWb, 32);
        clear(kTestBuf, 4);
        mqdBuild(kCmp, kCmpBell);
        if (!addQueue(kCmpBell, mc(kCmp + kMqd), mc(kCmp + kWb + 16), MES_QUEUE_TYPE_COMPUTE))
            return PhxBootStep::ComputeQueue;
        io.wr(seg1(0x2040), 0xCAFEDEAD);
        const uint32_t w = testWork(kCmp, 0, 0x40, kTestBuf, 0xFEEDF00D);
        io.vw(kCmp + kWb + 16, w);
        io.vw(kCmp + kWb + 20, 0);
        io.bell(kCmpBell * 4, w);
        if (!testDone(seg1(0x2040), kTestBuf, 0xFEEDF00D))
            return PhxBootStep::ComputeWork;
        return io.adopt({kCmp, 1024, kCmp + kWb, kCmpBell * 4, w, kCmpFence}) ? PhxBootStep::Done : PhxBootStep::AdoptCompute;
    }

    PhxBootStep gfxQueue() {
        clear(kGfxRing, kGfxRingDw);
        clear(kGfxWb, 32);
        clear(kGfxMqd, 512);
        constexpr uint32_t csb = sizeof(kCsbGfx11) / 4;
        for (uint32_t i = 0; i < csb; i++)
            io.vw(kGfxCsb + i * 4, kCsbGfx11[i]);
        io.wr(seg1(0x988), hi(mc(kGfxCsb))); io.wr(seg1(0x987), lo(mc(kGfxCsb)) & 0xfffffffc); io.wr(seg1(0x989), csb);
        io.vw(kTestBuf + 0x40, 0);
        const uint64_t rb = mc(kGfxRing) >> 8, rptr = mc(kGfxWb), wptr = mc(kGfxWb + 16), mqd = mc(kGfxMqd);
        const struct { uint32_t dw, v; } m[] = {
            {128, lo(mqd) & 0xfffffffc}, {129, hi(mqd)}, {162, 0x00000100}, {131, 0}, {134, 0}, {135, 0x00000a01},
            {136, lo(rb)}, {137, hi(rb)}, {139, lo(rptr) & 0xfffffffc}, {140, hi(rptr) & 0xffff},
            {141, lo(wptr) & 0xfffffffc}, {142, hi(wptr) & 0xffff}, {145, 0x00a00000 | 10u | 8u << 8 | 1u << 29},
            {143, kGfxBell << 2 | kBellEnable}, {138, 0}, {149, 0}, {150, 0}, {130, 1}};
        for (const auto &e : m)
            io.vw(kGfxMqd + e.dw * 4, e.v);
        if (!addQueue(kGfxBell, mqd, wptr, MES_QUEUE_TYPE_GFX))
            return PhxBootStep::GfxQueue;
        select(0, 0, 0, 0);
        io.wr(seg1(0x2041), 0xCAFEDEAD);
        for (uint32_t i = 0; i < csb; i++)   // gfx_v11_0_cp_gfx_start: the clear state first
            io.vw(kGfxRing + i * 4, kCsbGfx11[i]);
        const uint32_t w = testWork(kGfxRing, csb, 0x41, kTestBuf + 0x40, 0x6F7A6F7A);
        io.vw(kGfxWb + 16, w);
        io.vw(kGfxWb + 20, 0);
        io.bell(kGfxBell * 4, w);
        if (!testDone(seg1(0x2041), kTestBuf + 0x40, 0x6F7A6F7A))
            return PhxBootStep::GfxWork;
        return io.adopt({kGfxRing, kGfxRingDw, kGfxWb, kGfxBell * 4, w, kGfxFence | 1}) ? PhxBootStep::Done : PhxBootStep::AdoptGfx;
    }

    // Nothing uses SDMA, but while it stays halted the SMU counts the GPU as busy (B-73). A failure costs only power.
    bool sdmaStart() {
        const uint32_t cntl = io.rd(0x127C), halt = io.rd(0xF89A) | 1u;
        const uint64_t target = mc(kTestBuf + 0x200), poll = mc(kSdmaWb + 0x10), wb = mc(kSdmaWb), ring = mc(kSdmaRing);
        io.vw(kTestBuf + 0x200, 0);
        io.wr(0x127C, cntl | 1u << 28 | 1u);
        io.wr(0x1282, 0); io.wr(0x128E, 1); io.wr(0x129C, 0x1F000689);
        clear(kSdmaRing, 8);
        io.vw(kSdmaRing, 0x00000002); io.vw(kSdmaRing + 4, lo(target)); io.vw(kSdmaRing + 8, hi(target));
        io.vw(kSdmaRing + 12, 0); io.vw(kSdmaRing + 16, 0x5D5D5D5D);
        io.wr(0x12E0, 0x00040800);
        io.wr(0x12E3, 0); io.wr(0x12E4, 0); io.wr(0x12E5, 0); io.wr(0x12E6, 0);
        io.wr(0x1313, lo(poll)); io.wr(0x1312, hi(poll));
        io.wr(0x12E8, hi(wb)); io.wr(0x12E9, lo(wb));
        io.wr(0x12E0, 0x00841814); io.wr(0x12E1, lo(ring >> 8)); io.wr(0x12E2, lo(ring >> 40));
        io.wr(0x1315, 1); io.wr(0x12E5, 0); io.wr(0x12E6, 0); io.wr(0x1315, 0);
        io.wr(0xF89A, 0x08084000);
        io.wr(0x12E0, 0x00841815); io.wr(0x12EA, 0x101);
        io.vw(kSdmaWb + 0x10, 0x14);
        io.wr(0x1315, 1); io.wr(0x12E5, 0x14); io.wr(0x12E6, 0); io.wr(0x1315, 0);
        for (int i = 0; i < 200 && io.rd(0x12E3) != 0x14; i++)
            io.usleep(1000);
        if (io.vr(kTestBuf + 0x200) == 0x5D5D5D5D)
            return true;
        io.wr(0x12E0, 0x00040800); io.wr(0xF89A, halt); io.wr(0x127C, cntl);
        return false;
    }
};

#endif /* PHX_GPU_BOOT_H */
