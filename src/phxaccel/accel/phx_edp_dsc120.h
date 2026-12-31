// The Redmi Book Pro 15 2023's panel (3200x2000, eDP HBR2) from the mode the firmware lights it in, one uncompressed pipe
// at 48 Hz, to 120 Hz: two pipes joined by ODM 2:1, each half compressed by a DSC of its own (VESA DSC 1.1, 8 bpp, slices
// of 1600x100), and back. A port of the tool that has done it at every boot, redmibook-edp-dsc120 --mode odm2 --hz 120
// --dispclk 480 --dcfclk 200 --zstates 0x600: the same writes in the same order (tests/test_edp_dsc120.py), so that the
// driver can do it by itself after a sleep that cut the power.
//
// Io: rd(reg), wr(reg, value), usleep(us), dpcdRead(addr, &byte), dpcdWrite(addr, byte). Registers are DCN 3.1.4 dword
// offsets in BAR5; the caller keeps everybody else away from the display pipe meanwhile.
#pragma once
#include <stdint.h>

namespace phx {

enum class EdpStep : int32_t {
    Done = 0,
    NotFirmwareMode,   // not this panel in the firmware's mode: nothing touched
    Aux,               // the panel does not answer on AUX: nothing touched
    Dispclk,           // these four: undone, the firmware's mode is back
    SinkDsc,
    PpsPacket,
    NoFrames,
};

class EdpDsc120 {
public:
    static constexpr uint32_t kRegs = 0x16300;         // the BAR5 view must hold as many
    static constexpr uint32_t kPipeClock = 423360000;  // Hz per pipe: 3360 x 2100 x 120 / 2
    static constexpr uint32_t kRefreshMilliHz = 120000;

    template <class Io> static bool isOn(Io &io) {
        return io.rd(kOdmDataSrcSel) == kTwoSegments && timing(io) && io.rd(kDtoPhase) == kPipeClock && io.rd(kDtoModulo) == kDtoBase;
    }

    template <class Io> static bool isFirmwareMode(Io &io) {
        const uint32_t sel = io.rd(kOdmDataSrcSel);
        return sel != 0xFFFFFFFFu && !(sel & 3) && !(io.rd(kDscrm0) & 1) && (io.rd(kOtgControl) & 1) && timing(io) && io.rd(kViewportStart) == 0 &&
               io.rd(kViewportDim) == (2000u << 16 | 3200u);
    }

    bool canLeave() const { return count != 0; }

    template <class Io> EdpStep enter(Io &io) {
        if (!isFirmwareMode(io))
            return EdpStep::NotFirmwareMode;
        if (!io.dpcdRead(0x160, sinkDsc) || !io.dpcdRead(0x107, sinkSpread))
            return EdpStep::Aux;
        count = 0;
        dtoPhase = io.rd(kDtoPhase);
        const EdpStep s = go(io);
        if (s != EdpStep::Done)
            leave(io);
        return s;
    }

    template <class Io> void leave(Io &io) {
        if (!count)
            return;
        blank(io);
        io.wr(kVTotalControl, 0);
        io.wr(kVTotalMin, 0);
        io.wr(kVTotalMax, 0);
        io.wr(kMasterLock, 1);
        io.wr(kHubpCntl + kHubpStride, io.rd(kHubpCntl + kHubpStride) | 1);   // blank pipe 1 before its buffer goes
        while (count) {
            const Saved &s = saved[--count];
            if (s.reg == kVidStreamCntl)
                continue;   // unblank() turns the stream on again
            io.wr(s.reg, s.reg == kDigFifo ? s.val & ~1u : s.reg == kDet0 || s.reg == kDet1 ? s.val & 7 : s.val);
        }
        pixelClock(io, dtoPhase);
        resyncDioFifo(io);
        io.wr(kMasterLock, 0);
        io.dpcdWrite(0x160, sinkDsc);
        io.dpcdWrite(0x107, sinkSpread);
        unblank(io, dtoPhase, 0);
        smc(io, kSetDispclk, 400);
        smc(io, kSetDppclk, 400);
        smc(io, kSetDcfclk, 400);
        smc(io, kAllowZstates, 0x700);
        io.usleep(50000);
        io.wr(kOdmGlobal, io.rd(kOdmGlobal) | 1u << 12);
        count = 0;   // unblank() has saved again
    }

    // registers that enter() changes and leave() puts back
    static constexpr uint32_t kSavedMax = 128;
    uint32_t savedCount() const { return count; }

private:
    struct Saved { uint32_t reg, val; };
    Saved saved[kSavedMax] = {};
    uint32_t count = 0, dtoPhase = 0;
    uint8_t sinkDsc = 0, sinkSpread = 0;

    enum : uint32_t {
        kDentist = 0x124, kDscclk0Dto = 0x12C, kDscclk1Dto = 0x12D, kPixelRateDiv = 0x12F, kPixelRateCntl = 0x140, kDtoPhase = 0x141,
        kDtoModulo = 0x142, kDscclkDtoCtrl = 0x167, kDppclkDtoCtrl = 0x176, kDtoBase = 600000000,
        kIpRequest = 0x3555, kDet0 = 0x397B, kDet1 = 0x397C,
        kHubpStride = 0xDC, kViewportStart = 0x3AA9, kViewportDim = 0x3AAA, kViewportDimSec = 0x3AAE, kHubpCntl = 0x3AB3,
        kSurfaceLow = 0x3ACA, kSurfaceHigh = 0x3ACB,
        kDppStride = 0x16B, kRecoutStart = 0x41D1, kRecoutSize = 0x41D2, kMpcSize = 0x41D3,
        kMpcc0Control = 0x9003, kMpcc1TopSel = 0x9020, kMpcc1OppId = 0x9022, kMpcc1Control = 0x9023, kMpcOut0 = 0x9580, kMpcOut1 = 0x9584,
        kOppStride = 0x5A, kOppPipeCtrl = 0x4D4C, kDscrm0 = 0x4F24, kDsc0 = 0x64C0, kDsc1 = 0x651C,
        kOdmGlobal = 0x4F8A, kOdmDataSrcSel = 0x4F8B, kOdmDataFmt = 0x4F8C, kOdmBytesPerPixel = 0x4F8D, kOdmWidth = 0x4F8E, kOdmMem = 0x4F90,
        kTwoSegments = 0xFF100001,
        kHTotal = 0x4FEA, kHTimingCntl = 0x4FEE, kVTotal = 0x4FEF, kVTotalMin = 0x4FF0, kVTotalMax = 0x4FF1, kVTotalControl = 0x4FF3,
        kVSyncCntl = 0x4FF8, kOtgControl = 0x5001, kFrameCount = 0x500C, kMasterLock = 0x504A,
        kVpgAccess = 0x5528, kVpgData = 0x5529, kVpgUpdate = 0x552B, kVpgStatus = 0x552C,
        kDigFifo = 0x5551, kAfmtCntl = 0x5570, kPixelFormat = 0x55C9, kVidStreamCntl = 0x55CC, kSteerFifo = 0x55CD, kVidTiming = 0x55D0,
        kVidN = 0x55D1, kVidM = 0x55D2, kSecCntl = 0x55EB, kDpDscCntl = 0x5612, kSecCntl2 = 0x5613, kVbidMisc = 0x561A, kGsp11Cntl = 0x5621,
        kSmcMsg = 0x16283, kSmcArg = 0x16293, kSmcResp = 0x1629B,
        kSetDispclk = 0x04, kSetDppclk = 0x06, kSetDcfclk = 0x07, kAllowZstates = 0x15,
    };

    template <class Io> static bool timing(Io &io) { return io.rd(kHTotal) == 3359 && io.rd(kVTotal) == 2099; }

    // a write whose old value leave() puts back
    template <class Io> void set(Io &io, uint32_t reg, uint32_t val) {
        uint32_t i = 0;
        while (i < count && saved[i].reg != reg)
            i++;
        if (i == count && count < kSavedMax)
            saved[count++] = {reg, io.rd(reg)};
        io.wr(reg, val);
    }
    template <class Io> void setBits(Io &io, uint32_t reg, uint32_t mask, uint32_t val) { set(io, reg, (io.rd(reg) & ~mask) | val); }
    template <class Io> static void bits(Io &io, uint32_t reg, uint32_t mask, uint32_t val) { io.wr(reg, (io.rd(reg) & ~mask) | val); }
    template <class Io> static bool wait(Io &io, uint32_t reg, uint32_t mask, uint32_t want, uint32_t tries, uint32_t us) {
        for (uint32_t i = 0; i < tries; i++) {
            if ((io.rd(reg) & mask) == want)
                return true;
            io.usleep(us);
        }
        return false;
    }

    // the display's own mailbox to the SMU (VBIOSSMC)
    template <class Io> static bool smc(Io &io, uint32_t msg, uint32_t arg) {
        if (!answered(io))
            return false;
        io.wr(kSmcResp, 0);
        io.wr(kSmcArg, arg);
        io.wr(kSmcMsg, msg);
        return answered(io) == 1;
    }
    template <class Io> static uint32_t answered(Io &io) {
        for (uint32_t i = 0; i < 1000; i++) {
            if (const uint32_t r = io.rd(kSmcResp))
                return r;
            io.usleep(i < 20 ? 50 : 1000);
        }
        return 0;
    }

    template <class Io> void blank(Io &io) {   // Linux: enc314_stream_encoder_dp_blank
        setBits(io, kVidStreamCntl, 1, 0);
        wait(io, kVidStreamCntl, 1u << 16, 0, 100, 1000);
        setBits(io, kDigFifo, 1, 0);
        io.usleep(10000);
    }

    template <class Io> void unblank(Io &io, uint32_t clock, uint32_t odm) {   // enc314_stream_encoder_dp_unblank
        const uint32_t n = 0x8000, m = static_cast<uint32_t>(static_cast<uint64_t>(n) * (clock / 1000) / 540000);
        setBits(io, kVidTiming, 1u << 8, 0);
        set(io, kVidN, n);
        set(io, kVidM, m);
        setBits(io, kVidTiming, 1u << 8 | 3u << 10, 1u << 8 | odm << 10);
        setBits(io, kPixelFormat, 1u << 30, odm << 30);
        bits(io, kVidStreamCntl, 1, 0);
        wait(io, kVidStreamCntl, 1u << 16, 0, 100, 1000);
        const uint32_t flags = 1u << 0 | 1u << 6 | 1u << 12;   // reset, and both overflow flags
        bits(io, kSteerFifo, flags, flags);
        io.usleep(500);
        bits(io, kSteerFifo, flags, 0);
        io.usleep(1000);
        bits(io, kVidStreamCntl, 1, 1);
        // enc314_set_dig_input_mode, enc314_enable_fifo
        setBits(io, kDigFifo, 1u << 8 | 0x1Fu << 2, odm << 8 | 7u << 2);
        bits(io, kDigFifo, 2, 2);
        wait(io, kDigFifo, 1u << 20, 1u << 20, 50, 1000);
        bits(io, kDigFifo, 2, 0);
        wait(io, kDigFifo, 1u << 20, 0, 50, 1000);
        bits(io, kDigFifo, 1, 1);
    }

    template <class Io> void pixelClock(Io &io, uint32_t clock) {
        bits(io, kPixelRateCntl, 1u << 4, 0);
        io.wr(kDtoPhase, clock);
        io.wr(kDtoModulo, kDtoBase);
        bits(io, kPixelRateCntl, 1u << 4, 1u << 4);
    }

    template <class Io> static void resyncDioFifo(Io &io) {   // dccg314_trigger_dio_fifo_resync
        const uint32_t v = io.rd(kDentist);
        io.wr(kDentist, (v & ~0x7Fu) | ((v >> 8) & 0x7F));
    }

    template <class Io> void secondPipe(Io &io) {
        const uint32_t half = 2000u << 16 | 1600u;
        set(io, kDet0, 6);   // 384 KiB of the detile buffer each; the firmware gives pipe 1 none
        set(io, kDet1, 6);
        // The surface addresses come last, the high half first: writing the low half latches both.
        static const uint16_t hubp[] = {
            0x3AA5, 0x3AA7, 0x3AB1, 0x3AB4, 0x3AB6, 0x3ABE, 0x3AC7, 0x3ADB, 0x3ADC, 0x3AE0, 0x3AE9, 0x3AEB, 0x3AEC, 0x3AF4, 0x3B04, 0x3B05, 0x3B06,
            0x3B08, 0x3B09, 0x3B0A, 0x3B0B, 0x3B0D, 0x3B12, 0x3B13, 0x3B16, 0x3B17, 0x3B1D, 0x3B1E, 0x3B2C, 0x3ACF, 0x3ACE, kSurfaceHigh, kSurfaceLow };
        for (uint32_t r : hubp)
            io.wr(r + kHubpStride, io.rd(r));
        set(io, kViewportStart, 0);
        set(io, kViewportDim, half);
        set(io, kViewportDimSec, half);
        io.wr(kViewportStart + kHubpStride, 1600);
        io.wr(kViewportDim + kHubpStride, half);
        io.wr(kViewportDimSec + kHubpStride, half);
        io.wr(kHubpCntl + kHubpStride, io.rd(kHubpCntl) & ~5u);
        io.wr(kSurfaceHigh + kHubpStride, io.rd(kSurfaceHigh));
        io.wr(kSurfaceLow + kHubpStride, io.rd(kSurfaceLow));
        // 0x41C1 and 0x41C5, the filters' start phases, are 0 on pipe 0 but not on a pipe fresh from power gating, which
        // then shows its half one pixel up and to the left.
        static const uint16_t dpp[] = {
            0x4185, 0x418F, 0x4190, 0x4194, 0x4195, 0x4196, 0x419D, 0x41A0, 0x41A2, 0x41A5, 0x41A6, 0x41A8, 0x41AB, 0x41B1, 0x41B4, 0x41B6, 0x41BA,
            0x41BB, 0x41BC, 0x41BD, 0x41BE, 0x41C0, 0x41C1, 0x41C3, 0x41C4, 0x41C5, 0x41C6, 0x41C8, 0x41C9, 0x41CA, 0x41CD, 0x41CE, 0x41CF, 0x41D0,
            0x41D4, 0x41D5, 0x41D6, 0x41D8, 0x41D9, 0x41E2, 0x41E4, 0x41E7, 0x41E8, 0x41EA, 0x41ED, 0x41EF, 0x41F1, 0x41F4, 0x41F5, 0x41F7, 0x41FA };
        for (uint32_t r : dpp)
            io.wr(r + kDppStride, io.rd(r));
        set(io, kRecoutStart, 0);
        set(io, kRecoutSize, half);
        set(io, kMpcSize, half);
        io.wr(kRecoutStart + kDppStride, 0);
        io.wr(kRecoutSize + kDppStride, half);
        io.wr(kMpcSize + kDppStride, half);
        set(io, kMpcc1TopSel, 1);
        set(io, kMpcc1OppId, 1);
        set(io, kMpcc1Control, io.rd(kMpcc0Control));
        const uint32_t rate = 80u << 11 | 1u << 9;   // two pixels per clock, half the horizontal blank as flow control
        set(io, kMpcOut0, rate);
        set(io, kMpcOut1, rate | 1);
        static const uint16_t opp[] = { 0x4D01, 0x4D03, 0x4D04, 0x4D07, 0x4D14, 0x4D16, 0x4D52 };
        for (uint32_t r : opp)
            set(io, r + kOppStride, io.rd(r));
        set(io, kOppPipeCtrl + kOppStride, io.rd(kOppPipeCtrl) | 3);
    }

    template <class Io> void dsc(Io &io, uint32_t n) {   // Linux: dsc_write_to_registers, for 1600x2000 in slices of 1600x100
        static const uint32_t pps[23] = {
            0x89000011, 0x06403080, 0x07D00640, 0x00640640, 0x04210200, 0x0EA60020, 0x000C0016, 0x005800F9, 0x00000000, 0x10E01800, 0x20000C03, 0x330B0B06,
            0x382A1C0E, 0x69625446, 0x7B797770, 0x08807E7D, 0x00A10080, 0xF0E3F8C1, 0xE0E3E8E3, 0xE123E103, 0xD965D943, 0xD1A5D185, 0xD1EDD1A7 };
        const uint32_t base = n ? kDsc1 : kDsc0;
        set(io, base, 1);                               // clock on
        set(io, base + 0x01, 0);
        set(io, base + 0x05, 8u << 16);                 // 8 bits per component, RGB
        set(io, base + 0x06, 2000u << 16 | 1600u);
        set(io, base + 0x0A, 19u << 16 | 0xF);          // 20 slices down, one across; ICH reset at each line's end
        set(io, base + 0x0B, 0x3108);                   // rate buffer, bits
        set(io, base + 0x0D, 0);
        for (uint32_t i = 0; i < 23; i++)
            set(io, base + 0x0E + i, pps[i]);
        set(io, kDscrm0 + n, 1 | n << 4);
    }

    // The picture parameter set for the panel (VESA DSC 1.1 table 4-1: 3200x2000, two slices of 1600 across), 128 bytes in the
    // stream encoder's packets 11 to 14.
    template <class Io> bool ppsPackets(Io &io) {
        static const uint32_t pps[32] = {
            0x89000011, 0xD0078030, 0x6400800C, 0x40064006, 0x21040002, 0xA60E2000, 0x0C001600, 0x5800F900, 0xE0100018, 0x00200C03, 0x330B0B06, 0x382A1C0E,
            0x69625446, 0x7B797770, 0x02017E7D, 0x40090001, 0xFC19BE09, 0xF819FA19, 0x781A381A, 0xF62AB61A, 0x742B342B, 0xF46B743B };
        setBits(io, kAfmtCntl, 1, 1);
        setBits(io, kSecCntl2, 1u << 28, 1u << 28);
        for (uint32_t p = 11; p < 15; p++) {
            auto word = [&](uint32_t i) { return i ? pps[(p - 11) * 8 + i - 1] : 0x007F1000u; };
            bool same = false;
            for (int tries = 0; tries < 3 && !same; tries++) {
                io.wr(kVpgStatus, 0x10);
                // The index moves on with every access to the data, the read-back after a write included: set it for each word.
                for (uint32_t i = 0; i < 9; i++) {
                    io.wr(kVpgAccess, p * 9 + i);
                    io.wr(kVpgData, word(i));
                }
                same = true;
                for (uint32_t i = 0; i < 9; i++) {
                    io.wr(kVpgAccess, p * 9 + i);
                    same &= io.rd(kVpgData) == word(i);
                }
            }
            if (!same)
                return false;
            io.wr(kVpgUpdate, 1u << p);
        }
        setBits(io, kGsp11Cntl, 0xFFFFu << 16 | 1u << 4 | 1u << 7, 2u << 16 | 1u << 4);
        setBits(io, kVbidMisc, 0x7FFFu << 16 | 1u << 15, 3u << 16);
        setBits(io, kSecCntl, 1, 1);
        return true;
    }

    template <class Io> EdpStep go(Io &io) {
        set(io, kIpRequest, 1);
        static const uint32_t domains[] = { 0x3544, 0x3546, 0x3549, 0x354B };   // HUBP1, DPP1, DSC0, DSC1
        for (uint32_t domain : domains) {
            set(io, domain, 0);
            wait(io, domain + 1, 3u << 30, 0, 50, 2000);
        }
        smc(io, kAllowZstates, 0x600);
        smc(io, kSetDcfclk, 200);
        if (!smc(io, kSetDispclk, 480))
            return EdpStep::Dispclk;
        smc(io, kSetDppclk, 480);
        set(io, kDppclkDtoCtrl, 0);
        set(io, kDscclk0Dto, 0);
        set(io, kDscclk1Dto, 0);
        set(io, kDscclkDtoCtrl, 0);
        blank(io);
        if (!io.dpcdWrite(0x160, 1))
            return EdpStep::SinkDsc;
        io.wr(kMasterLock, 1);
        secondPipe(io);
        dsc(io, 0);
        dsc(io, 1);
        setBits(io, kPixelRateDiv, 7, 2);
        set(io, kOdmMem, 5);
        set(io, kOdmDataSrcSel, kTwoSegments);
        set(io, kOdmWidth, 1600u << 16 | 1600u);
        set(io, kOdmDataFmt, 0x10);
        set(io, kOdmBytesPerPixel, 0x10000000);
        setBits(io, kVSyncCntl, 1u << 8, 0);
        setBits(io, kHTimingCntl, 3, 1);
        if (!ppsPackets(io))
            return EdpStep::PpsPacket;
        set(io, kDpDscCntl, 1);
        bits(io, kPixelRateCntl, 1u << 4, 0);
        set(io, kDtoPhase, kPipeClock);
        set(io, kDtoModulo, kDtoBase);
        bits(io, kPixelRateCntl, 1u << 4, 1u << 4);
        set(io, kVTotal, 2099);
        resyncDioFifo(io);
        io.wr(kMasterLock, 0);
        unblank(io, kPipeClock, 1);
        const uint32_t before = io.rd(kFrameCount);
        io.usleep(50000);
        io.wr(kOdmGlobal, io.rd(kOdmGlobal) | 1u << 12);   // clear the underflow flag
        return ((io.rd(kFrameCount) - before) & 0xFFFFFF) >= 4 ? EdpStep::Done : EdpStep::NoFrames;
    }
};

}  // namespace phx
