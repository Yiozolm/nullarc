"""The kernel's GPU bring-up (PhxGpuBoot.h) must do to the hardware exactly what the boot scripts and mesboot do."""
import os
import pathlib
import subprocess
import tempfile
import unittest

import test_bringup_failures
import test_phxctl_cli

ROOT = pathlib.Path(__file__).resolve().parents[1]
REDMI = {'phx-fb-phys': 0x480000000, 'phx-fb-mc-base': 0x8000000000, 'phx-fb-size': 0x20000000,
         'phx-fb-aper-len': 0x10000000, 'phx-bootfb-bytes': 25600000}
OTHER = {'phx-fb-phys': 0x17E0000000, 'phx-fb-mc-base': 0x9000000000, 'phx-fb-size': 0x180000000,
         'phx-fb-aper-len': 0x10000000, 'phx-bootfb-bytes': 16384000}
GRBM_SELECT = 0xA900

# Answers like test_phxctl_cli's fake IOKit, so that both sides take the same path. Prints one line per hardware access.
FAKE = r'''
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include "phxbringup/PhxGpuBoot.h"

struct Fake {
    PhxBootLayout l; std::string fail;
    std::map<uint64_t,uint32_t> vram;
    uint32_t seq=0, gfx=0, sdma=0, cp=0; uint32_t adopted=0; uint64_t slept=0; uint32_t tmr=0x4A00000;
    bool is(const char *what) const { return fail==what; }
    uint32_t rd(uint32_t r) {
        if (r==0xC040 || r==0xC041) return 0xDEADBEEF;
        if (r==0x12E3) return sdma;
        if (r==0xF89A) return 0x08084001;
        if (r==0x127C) return 0x2440;
        if (r==0xEE7E) return is("rlc") ? 0x1Fu : is("rlc-off") ? 0xFFFFFFFFu : 0xC000001Fu;
        if (r==0x21A0) return is("cp-busy") ? 1u : 0u;
        return 0;
    }
    void wr(uint32_t r, uint32_t v) { if (r==0x12E5 && !is("sdma")) sdma=v; printf("W %u %u\n",r,v); }
    uint32_t vr(uint64_t o) {
        if (o==phxPspRingOffset(l.console)+0x4000+864+16) return tmr;
        if (o==0x2511000+32) return is("mes") ? 0 : seq;
        if (o==0x2511000+64) return is("mes-status") ? 0 : 1;
        if (o==0x2520200 && sdma) return 0x5D5D5D5D;
        if (o==0x2520000) return is("compute") ? 0 : 0xFEEDF00D;
        if (o==0x2520040) return is("gfx") ? 0 : 0x6F7A6F7A;
        return 0;
    }
    void vw(uint64_t o, uint32_t v) { assert(o+4<=l.aperture && !(o&3)); printf("V %llu %u\n",(unsigned long long)o,v); }
    void bell(uint64_t o, uint64_t v) { if (o==0x16*4) seq++; printf("B %llu %llu\n",(unsigned long long)o,(unsigned long long)v); }
    void usleep(uint32_t us) { slept+=us; }
    void pspDestroy() { printf("P destroy\n"); }
    bool pspCreate(uint64_t off) { printf("P create %llu\n",(unsigned long long)off); return !is("ring"); }
    bool stage(uint32_t i, uint32_t off) { printf("S %u %u\n",i,off); return !is("stage"); }
    bool psp(uint32_t cmd, const uint32_t (&w)[6]) {
        printf("C %u %u %u %u %u %u %u\n",cmd,w[0],w[1],w[2],w[3],w[4],w[5]);
        return !(is("toc") && cmd==0x20) && !(is("tmr") && cmd==5) && !(is("fw") && cmd==6 && w[3]==68) && !(is("autoload") && cmd==0x21);
    }
    bool smu(uint32_t m, uint32_t a) { printf("M %u %u\n",m,a); return !(is("smu") && m==0x16); }
    bool adopt(const uint64_t (&q)[6]) {
        printf("A %llu %llu %llu %llu %llu %llu\n",(unsigned long long)q[0],(unsigned long long)q[1],(unsigned long long)q[2],
               (unsigned long long)q[3],(unsigned long long)q[4],(unsigned long long)q[5]);
        return !is(adopted++ ? "adopt-gfx" : "adopt");
    }
};
// <mc> <phys> <size> <aperture> <console> <tmr size> <failure> <sdma> <type:off:size>...
int main(int argc, char **argv) {
    Fake f; f.l={strtoull(argv[1],0,0),strtoull(argv[2],0,0),strtoull(argv[3],0,0),strtoull(argv[4],0,0),strtoull(argv[5],0,0)};
    f.tmr=strtoul(argv[6],0,0); f.fail=argv[7];
    PhxFwImage fw[32]; uint32_t n=0;
    for (int i=9;i<argc;i++) { char *e; fw[n].type=strtoul(argv[i],&e,0); fw[n].stageOff=strtoul(e+1,&e,0); fw[n++].size=strtoul(e+1,&e,0); }
    PhxGpuBoot<Fake> boot(f,f.l);
    const PhxBootStep s=boot.run(fw,n,atoi(argv[8]));
    printf("R %u %d %u %llu\n",(unsigned)s,boot.sdmaRunning(),f.adopted,(unsigned long long)f.slept);
}
'''
STEPS = ('None Layout PspRing LoadToc SetupTmr LoadFirmware AutoloadRlc Smu RlcReady MesResources MesStatus ComputeQueue '
         'ComputeWork AdoptCompute GfxQueue GfxWork AdoptGfx Done').split()


def selects_where_used(trace):
    """GRBM_GFX_CNTL only picks the target of the register writes after it, and mesboot also moves it to print a queue's
    state: keep each selection only in front of the first write it applies to."""
    out, current, wanted = [], 0, 0
    for entry in trace:
        if entry[:2] == ['W', GRBM_SELECT]:
            wanted = entry[2]
            continue
        if entry[0] == 'W' and wanted != current:
            out.append(['W', GRBM_SELECT, wanted])
            current = wanted
        out.append(entry)
    return out + [['W', GRBM_SELECT, wanted]]


class GpuBootTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.base = pathlib.Path(cls.temp.name)
        (cls.base / 'boot.cpp').write_text(FAKE)
        subprocess.run(['clang++', '-std=c++17', '-O1', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-I', str(ROOT / 'src'), str(cls.base / 'boot.cpp'), '-o', str(cls.base / 'boot')], check=True)
        test_phxctl_cli.TransportCLI.setUpClass()
        cls.addClassCleanup(test_phxctl_cli.TransportCLI.doClassCleanups)
        cls.cli = test_phxctl_cli.TransportCLI()

    def scripts(self, layout, tmr):
        """What full.sh and bringup5.sh ask phxctl for, as the port's fake hardware prints it, and the firmware list."""
        rc, events, _ = test_bringup_failures.BringupFailureTest().run_script('full.sh', layout=layout, tmr=tmr)
        self.assertEqual(rc, 0)
        trace, images = [], []
        fw = layout['phx-fb-mc-base'] + 0x4000000
        for name, args in events:
            if name == 'mesboot':
                trace.append(['mesboot', args[0]])
            if name != 'phxctl':
                continue
            n = [int(a, 0) for a in args[1:] if a[0].isdigit()]
            if args[0] == 'psp':
                trace.append(['P', args[1]] + n)
            elif args[0] == 'stage':          # file offset, size, fw_buf offset
                images.append((0xFFFF, n[2], n[1]))
                trace.append(['S', 0, n[2]])
            elif args[0] == 'raw':
                trace.append(['C'] + n)
            elif args[0] == 'loadfw':         # file offset, size, type, fw_buf offset
                trace.append(['S', len(images), n[3]])
                images.append((n[2], n[3], n[1]))
                trace.append(['C', 6, (fw + n[3]) & 0xffffffff, (fw + n[3]) >> 32, n[1], n[2], 0, 0])
            elif args[0] == 'autoload':
                trace.append(['C', 0x21] + [0] * 6)
            elif args[0] == 'smu':
                trace.append(['M'] + n)
            elif args[0] == 'wreg':
                trace.append(['W'] + n)
            elif args[0] == 'fwsnap':         # what the kernel will bring the GPU up from
                snapshot = [(int(args[i + 3], 0), int(args[i + 4], 0), int(args[i + 2], 0)) for i in range(2, len(args), 5)]
        self.assertEqual(snapshot, images)
        return trace, images

    def mesboot(self, layout, step, **env):
        env = dict(env, FAKE_FB_MC=str(layout['phx-fb-mc-base']), FAKE_FB_PA=str(layout['phx-fb-phys']),
                   FAKE_FB_SIZE=str(layout['phx-fb-size']))
        result, calls = self.cli.run_cli('mesboot', [step], **env)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        kinds = {108: 'W', 109: 'V', 110: 'B', 112: 'A'}
        trace = [[kinds[c[0]]] + c[2:] for c in calls if c[0] in kinds]
        return [[e[0], e[1], e[2] | e[3] << 32] if e[0] == 'B' else e for e in trace]

    def port(self, layout, images, fail='', sdma=1, tmr=0x4A00000):
        out = subprocess.run([str(self.base / 'boot')] + [str(layout[k]) for k in (
            'phx-fb-mc-base', 'phx-fb-phys', 'phx-fb-size', 'phx-fb-aper-len', 'phx-bootfb-bytes')] +
            [str(tmr), fail, str(sdma)] + ['%d:%d:%d' % i for i in images], check=True, capture_output=True, text=True).stdout
        lines = [[f if f.isalpha() else int(f) for f in line.split()] for line in out.splitlines()]
        return lines[:-1], STEPS[lines[-1][1]], lines[-1][2:]

    def test_same_hardware_accesses_as_the_boot_scripts(self):
        for layout in (REDMI, OTHER):
            with self.subTest(layout=layout):
                script, images = self.scripts(layout, '04a00000')
                self.assertEqual(len(images), 18)
                cut = script.index(['mesboot', 'gart'])
                self.assertEqual(script[cut:], [['mesboot', 'gart'], ['mesboot', 'mes'], ['mesboot', 'kiqsched']])
                expected = script[:cut]
                expected += self.mesboot(layout, 'gart') + self.mesboot(layout, 'mes')
                expected += self.mesboot(layout, 'kiqsched', MESBOOT_MC='1', MESBOOT_CS='1', ADOPT='1', MESBOOT_GFX='1',
                                         ADOPT_GFX='1')
                got, step, (sdma, adopted, slept) = self.port(layout, images)
                self.assertEqual((step, sdma, adopted), ('Done', 1, 2))
                self.assertLess(slept, 300000)
                expected, got = selects_where_used(expected), selects_where_used(got)
                self.assertGreater(len(got), 70000)
                for i, (e, g) in enumerate(zip(expected, got)):
                    self.assertEqual(g, e, 'access %d, after %s' % (i, got[max(0, i - 3):i]))
                self.assertEqual(len(got), len(expected))

    def test_every_failure_stops_at_its_step(self):
        _, images = self.scripts(REDMI, '04a00000')
        for fail, step in (('ring', 'PspRing'), ('stage', 'LoadToc'), ('toc', 'LoadToc'), ('tmr', 'SetupTmr'), ('fw', 'LoadFirmware'),
                           ('autoload', 'AutoloadRlc'), ('smu', 'Smu'), ('rlc', 'RlcReady'), ('rlc-off', 'RlcReady'),
                           ('cp-busy', 'RlcReady'), ('mes', 'MesResources'), ('mes-status', 'MesResources'),
                           ('compute', 'ComputeWork'), ('adopt', 'AdoptCompute'), ('gfx', 'GfxWork'), ('adopt-gfx', 'AdoptGfx')):
            with self.subTest(fail=fail):
                trace, got, (_, _, slept) = self.port(REDMI, images, fail)
                self.assertEqual(got, step)
                self.assertLess(slept, 3000000)   # a wake waits for this
                if STEPS.index(step) < STEPS.index('Smu'):
                    self.assertFalse(any(e[0] in 'MWVB' for e in trace))   # the GPU is untouched beyond the PSP
        # SDMA only saves power: it is halted again and the boot goes on
        trace, got, (sdma, adopted, _) = self.port(REDMI, images, 'sdma')
        self.assertEqual((got, sdma, adopted), ('Done', 0, 2))
        self.assertEqual(trace[-3:], [['W', 0x12E0, 0x00040800], ['W', 0xF89A, 0x08084001], ['W', 0x127C, 0x2440]])
        trace, got, (sdma, _, _) = self.port(REDMI, images, sdma=0)
        self.assertEqual((got, sdma), ('Done', 0))
        self.assertFalse(any(e[:2] in (['W', 0xF89A], ['W', 0x127C]) for e in trace))

    def test_layouts_and_firmware_lists_that_do_not_fit_touch_nothing(self):
        _, images = self.scripts(REDMI, '04a00000')
        for change in ({'phx-fb-phys': 0}, {'phx-fb-mc-base': 0x8000000001}, {'phx-fb-size': 0xB000000},
                       {'phx-fb-aper-len': 0x8000000}, {'phx-bootfb-bytes': 32 << 20}):
            with self.subTest(change=change):
                trace, step, _ = self.port(dict(REDMI, **change), images)
                self.assertEqual((trace, step), ([], 'Layout'))
        for bad in (images[:-1], images[1:] + images[:1], []):
            self.assertEqual(self.port(REDMI, bad)[:2], ([], 'Layout'))
        for tmr in (0, 0x1000, 0x4A00800, 0x8001000):
            trace, step, _ = self.port(REDMI, images, tmr=tmr)
            self.assertEqual(step, 'LoadToc')
            self.assertFalse(any(e[:2] == ['C', 5] for e in trace))


if __name__ == '__main__':
    unittest.main()
