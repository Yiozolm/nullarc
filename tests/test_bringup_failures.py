"""Run bring-up scripts with fake GPU commands, watchdog and filesystem paths."""
import atexit
import functools
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
# Stands in for every command, by its name; compiled, as a script would start an interpreter some 40 times per run
FAKE = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static const char *env(const char *name) { const char *v = getenv(name); return v ? v : ""; }
int main(int argc, char **argv) {
    const char *name = strrchr(argv[0], '/') ? strrchr(argv[0], '/') + 1 : argv[0], *first = argc > 1 ? argv[1] : "";
    char path[1024], command[4096];
    snprintf(path, sizeof(path), "%s/events", env("BOOT_TEST"));
    char line[65536];   // written at once: the watchdog's shutdown runs in the background
    int n = snprintf(line, sizeof(line), "[\"%s\", [", name);
    for (int i = 1; i < argc; i++) n += snprintf(line + n, sizeof(line) - n, "%s\"%s\"", i > 1 ? ", " : "", argv[i]);
    snprintf(line + n, sizeof(line) - n, "]]\n");
    FILE *f = fopen(path, "a");
    if (!f || fputs(line, f) < 0 || fclose(f)) return 99;
    snprintf(command, sizeof(command), "%s%s%s%s%s", name, argc > 1 ? " " : "", first, argc > 2 ? " " : "", argc > 2 ? argv[2] : "");
    int accel = 0, amdfb = 0;
    for (int i = 1; i < argc; i++) { accel |= !strcmp(argv[i], "NMXAccel"); amdfb |= !strcmp(argv[i], "PhxAMDFB"); }
    const int phxctl = !strcmp(name, "phxctl"), loadfw = phxctl && !strcmp(first, "loadfw");
    if (!strcmp(name, "id")) puts("0");
    else if (!strcmp(name, "ioreg")) {
        fputs(env("BOOT_FB_LAYOUT"), stdout);
        printf("class %s\n\"phx-build\" = 34\n", strcmp(env("BOOT_M2"), "1") ? "IONDRVFramebuffer" : amdfb ? "PhxAMDFB" : accel ? "NMXAccel" : "IOFramebuffer");
    } else if (phxctl && !strcmp(first, "vram")) printf("\nvram+0x%08lx: %s\n", strtoul(argv[2], NULL, 0), env("BOOT_TMR"));
    else if (loadfw) printf("loadfw fw -> kr 0x00000000  status %s\n", env("BOOT_FW_STATUS"));
    else if (phxctl) puts(strcmp(first, "gpuboot") ? "ok" : "gpuboot -> kr 0x00000000  step 17");
    else if (!strcmp(name, "mesboot")) puts("compute: ready");
    fflush(stdout);
    if (*env("BOOT_FAIL") && (!strcmp(command, env("BOOT_FAIL")) || (loadfw && !strcmp(env("BOOT_FAIL"), "loadfw")))) return 7;
    return strcmp(name, "kill") ? 0 : atoi(env("KILL_STATUS"));
}
'''


@functools.lru_cache(maxsize=None)
def fake_command():
    tmp = tempfile.TemporaryDirectory()
    atexit.register(tmp.cleanup)
    source = Path(tmp.name) / 'fake.c'
    source.write_text(FAKE)
    subprocess.run(['cc', '-Wall', '-Wextra', '-Werror', str(source), '-o', str(Path(tmp.name) / 'fake')], check=True)
    return Path(tmp.name) / 'fake'


class BringupFailureTest(unittest.TestCase):
    def run_script(self, name, fail='', kill_status=0, boot_full_status=0, m2=False, arming=False, layout=None,
                   tmr='04000000', fw_status='0x00000000', kernel=False, pending=None):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            gpu = base / 'gpu'
            (gpu / 'phxctl').mkdir(parents=True)
            commands = base / 'bin'
            commands.mkdir()
            fake = fake_command()
            for command in ('id','sleep','shutdown','kill','sysctl','sync','nvram','ioreg'):
                (commands / command).symlink_to(fake)
            for command in ('phxctl','mesboot','panel-tool'):
                (gpu / 'phxctl' / command).symlink_to(fake)
            for script in ('bringup5.sh','full.sh'):
                text = (ROOT / 'tools/phxctl' / script).read_text().replace('~/gpu',str(gpu)).replace('/bin/kill',str(commands/'kill'))
                (gpu / script).write_text(text)
            path = gpu / name
            if name == 'phxboot.sh':
                text = (ROOT / 'tools/phxctl/phxboot.sh').read_text()
                text = text.replace('G=/Users/Shared/gpu; export HOME=/Users/Shared','G='+str(gpu))
                text = text.replace('/usr/local/libexec/redmibook-edp-dsc120',str(gpu/'phxctl/panel-tool'))
                text = text.replace('/var/log/phxboot.log',str(base/'boot.log'))
                text = text.replace('/var/db/phxboot.pending',str(base/'pending'))
                text = text.replace('/Library/GPUBundles/nvmtl-allow.txt',str(base/'allow'))
                text = text.replace('/Library/Logs/DiagnosticReports',str(base/'reports'))
                # Exercise the real dependency checks and stop before normal configuration/watcher.
                end = text.index('# a copied frame completes' if arming else '# no BO cache flushing per submit/wait')
                path.write_text(text[:end]+('fi\n' if arming else '')+'echo reached >> "$G/../reached"\n')
                (gpu/'full.sh').write_text('echo "compute: attempted"\nexit '+str(boot_full_status)+'\n')
            if kernel:
                (gpu/'phxboot-kernel').touch()
            if pending is not None:
                (base/'pending').write_text(pending)
            result = subprocess.run(['bash', str(path),'kiqsched'],capture_output=True,text=True,timeout=10,
                                    env=dict(os.environ,PATH=str(commands)+':/usr/bin:/bin',BOOT_TEST=str(base),
                                             BOOT_FAIL=fail,KILL_STATUS=str(kill_status),BOOT_M2=str(int(m2)),
                                             BOOT_TMR=tmr,BOOT_FW_STATUS=fw_status,KERNEL='1' if kernel else '',
                                             BOOT_FB_LAYOUT=''.join('    "%s" = %s\n' % i for i in (layout if layout is not None else {
                                                 'phx-fb-phys': 0x6A04000000, 'phx-fb-mc-base': 0x8000000000,
                                                 'phx-fb-size': 0x20000000, 'phx-fb-aper-len': 0x10000000}).items())))
            events = [json.loads(s) for s in (base/'events').read_text().splitlines()]
            self.output = result.stdout + result.stderr
            self.flags = {f.name for f in gpu.glob('phxboot-kernel*')}
            self.pending = (base/'pending').read_text() if (base/'pending').exists() else None
            return result.returncode, events, (base/'reached').exists()

    def test_tmr_uses_captured_physical_and_mc_addresses(self):
        for physical, mc in ((0x6A04000000, 0x8000000000), (0x17E0000000, 0x9000000000)):
            with self.subTest(physical=physical):
                rc, events, _ = self.run_script('bringup5.sh', layout={
                    'phx-fb-phys': physical, 'phx-fb-mc-base': mc,
                    'phx-fb-size': 0x80000000, 'phx-fb-aper-len': 0x10000000})
                self.assertEqual(rc, 0)
                commands = [[int(a, 0) for a in args[1:]] for name,args in events
                            if name == 'phxctl' and args[0] == 'raw']
                self.assertIn([0x20, (mc + 0x4000000) & 0xffffffff,
                               (mc + 0x4000000) >> 32, 0x900, 0, 0, 0], commands)
                self.assertIn([5, (mc + 0x8000000) & 0xffffffff,
                               (mc + 0x8000000) >> 32, 0x4000000, 2,
                               (physical + 0x8000000) & 0xffffffff,
                               (physical + 0x8000000) >> 32], commands)

    def test_tmr_has_the_size_load_toc_asks_for(self):
        rc, events, _ = self.run_script('bringup5.sh', tmr='04a00000')
        self.assertEqual(rc, 0)
        commands = [args for name, args in events if name == 'phxctl']
        toc = next(i for i, args in enumerate(commands) if args[:2] == ['raw', '0x20'])
        # resp.tmr_size, in the command buffer of the ring created above
        ring = next(int(args[2], 0) for args in commands if args[:2] == ['psp', 'create'])
        self.assertEqual([int(a, 0) for a in commands[toc + 1][1:]], [ring + 0x4000 + 864 + 16, 1])
        self.assertEqual(commands[toc + 2][:2], ['raw', '0x5'])
        self.assertEqual(int(commands[toc + 2][4], 0), 0x4A00000)

    def test_implausible_tmr_size_stops_before_setup_without_a_reboot(self):
        # zero, too small, unaligned, over the cap, unreadable, and past the end of a 192 MiB carve-out
        small = {'phx-fb-phys': 0x6A04000000, 'phx-fb-mc-base': 0x8000000000,
                 'phx-fb-size': 0xC000000, 'phx-fb-aper-len': 0x10000000}
        for tmr, layout in (('00000000', None), ('00001000', None), ('04a00800', None), ('08001000', None),
                            ('error', None), ('04a00000', small)):
            with self.subTest(tmr=tmr, layout=layout):
                rc, events, _ = self.run_script('bringup5.sh', tmr=tmr, layout=layout)
                self.assertEqual(rc, 1)
                self.assertFalse(any(name == 'phxctl' and (args[:2] == ['raw', '0x5'] or args[0] in ('loadfw', 'autoload', 'smu'))
                                     for name, args in events))
                self.assertEqual(sum(name == 'kill' for name, args in events), 1)

    def test_refused_firmware_stops_before_the_smu_without_a_reboot(self):
        rc, events, _ = self.run_script('bringup5.sh', fw_status='0xffff000b')
        self.assertEqual(rc, 1)
        self.assertEqual(sum(name == 'phxctl' and args[0] == 'loadfw' for name, args in events), 17)
        self.assertFalse(any(name == 'phxctl' and args[0] in ('autoload', 'smu') for name, args in events))
        self.assertEqual(sum(name == 'kill' for name, args in events), 1)

    def test_full_reports_why_bringup_stopped(self):
        rc, events, _ = self.run_script('full.sh', tmr='00000000')
        self.assertEqual(rc, 1)
        self.assertIn('bringup5 failed: LOAD_TOC gave an implausible TMR size', self.output)
        self.assertFalse(any(name == 'mesboot' for name, args in events))

    def test_invalid_layout_aborts_before_hardware_or_watchdog(self):
        valid = {'phx-fb-phys': 0x17E0000000, 'phx-fb-mc-base': 0x8000000000,
                 'phx-fb-size': 0x80000000, 'phx-fb-aper-len': 0x10000000}
        invalid = [{}]
        for key in valid:
            for value in ('missing', 'bad', -1, 0, 0x7fffffffffffffff):
                layout = dict(valid)
                if value == 'missing': del layout[key]
                else: layout[key] = value
                invalid.append(layout)
        invalid += [dict(valid, **{key: value}) for key,value in (
            ('phx-fb-phys', 0x17E0000001), ('phx-fb-mc-base', 0x8000000001),
            ('phx-fb-size', 0xbffffff), ('phx-fb-aper-len', 0xbffffff))]
        for layout in invalid:
            with self.subTest(layout=layout):
                rc, events, _ = self.run_script('bringup5.sh', layout=layout)
                self.assertNotEqual(rc, 0)
                self.assertFalse(any(name in ('phxctl', 'shutdown', 'kill') for name,args in events))

    def test_psp_ring_offset_respects_boot_console_size(self):
        base_layout = {'phx-fb-phys': 0x17E0000000, 'phx-fb-mc-base': 0x8000000000,
                       'phx-fb-size': 0x20000000, 'phx-fb-aper-len': 0x10000000}
        for console_bytes, expected_ring in ((None, 0x1100000), (2560 * 1600 * 4, 0x1100000),
                                             (3200 * 2000 * 4, 0x1a00000)):
            layout = dict(base_layout)
            if console_bytes is not None:
                layout['phx-bootfb-bytes'] = console_bytes
            with self.subTest(console_bytes=console_bytes):
                rc, events, _ = self.run_script('bringup5.sh', layout=layout)
                self.assertEqual(rc, 0)
                creates = [int(args[2], 0) for name, args in events
                           if name == 'phxctl' and args[:2] == ['psp', 'create']]
                self.assertEqual(creates, [expected_ring])
        for bad_console in (31 * 1024 * 1024, 'bad', -1):
            with self.subTest(bad_console=bad_console):
                rc, events, _ = self.run_script('bringup5.sh', layout=dict(base_layout, **{'phx-bootfb-bytes': bad_console}))
                self.assertNotEqual(rc, 0)
                self.assertFalse(any(name in ('phxctl', 'shutdown', 'kill') for name, args in events))

    def test_create_failure_aborts_before_firmware(self):
        rc, events, _ = self.run_script('bringup5.sh', 'phxctl psp create')
        self.assertEqual(rc,7)
        self.assertFalse(any(e[0]=='phxctl' and e[1][0]=='stage' for e in events))
        self.assertFalse(any(e[0]=='kill' for e in events))

    def test_firmware_and_smu_failures_survive_output_pipelines(self):
        for fail in ('phxctl loadfw', 'phxctl smu 0x3'):
            with self.subTest(fail=fail):
                target = 'loadfw' if fail=='phxctl loadfw' else fail
                rc, events, _ = self.run_script('bringup5.sh', target)
                self.assertEqual(rc,7)
                self.assertFalse(any(e[0]=='kill' for e in events))

    def test_best_effort_destroy_does_not_abort(self):
        rc, _, _ = self.run_script('bringup5.sh','phxctl psp destroy')
        self.assertEqual(rc,0)

    def test_the_kernel_gets_the_images_the_psp_got(self):
        rc, events, _ = self.run_script('bringup5.sh')
        self.assertEqual(rc, 0)
        calls = [args for name, args in events if name == 'phxctl']
        loads = [args[1:] for args in calls if args[0] == 'loadfw']
        toc = next(args for args in calls if args[0] == 'stage')
        snap = calls[-1]
        self.assertEqual(snap[:2], ['fwsnap', '0'])
        self.assertEqual([snap[i:i + 5] for i in range(2, len(snap), 5)], [toc[1:4] + ['0xFFFF', '0x0']] + loads)
        # an older driver without the copy still boots
        rc, events, _ = self.run_script('full.sh', 'phxctl fwsnap 0')
        self.assertEqual(rc, 0)
        self.assertIn('kiqsched', [args[0] for name, args in events if name == 'mesboot'])

    def test_kernel_mode_leaves_the_hardware_to_the_driver(self):
        rc, events, _ = self.run_script('full.sh', kernel=True)
        self.assertEqual(rc, 0, self.output)
        self.assertEqual([args[0] for name, args in events if name in ('phxctl', 'mesboot')], ['fwsnap', 'gpuboot'])
        self.assertEqual(sum(name == 'kill' for name, _ in events), 1)
        for fail in ('phxctl fwsnap 0', 'phxctl gpuboot'):
            with self.subTest(fail=fail):
                rc, events, _ = self.run_script('full.sh', fail, kernel=True)
                self.assertEqual(rc, 7)
                self.assertIn('bringup5 failed', self.output)
                self.assertFalse(any(name in ('kill', 'mesboot') for name, _ in events))

    def test_kernel_mode_is_tried_once_until_it_has_worked(self):
        for fail_status in (0, 7):
            with self.subTest(status=fail_status):
                rc, events, reached = self.run_script('phxboot.sh', boot_full_status=fail_status, m2=True, kernel=True)
                self.assertEqual(self.flags, {'phxboot-kernel.tried'})   # put back only at the end of the boot
                self.assertEqual(reached, fail_status == 0)
                # a failure goes back to the scripts and leaves the 120 Hz framebuffer armed
                self.assertEqual(['shutdown', ['-r', 'now']] in events, fail_status != 0)
                self.assertFalse(any(name == 'nvram' for name, _ in events))
                self.assertEqual(self.pending, 'kernel\n' if fail_status == 0 else None)

    def test_an_unfinished_kernel_attempt_does_not_trip_the_kill_switch(self):
        for marker, goes_on in (('kernel\n', True), ('', False)):
            with self.subTest(marker=marker):
                _, _, reached = self.run_script('phxboot.sh', pending=marker)
                self.assertEqual(reached, goes_on)

    def test_missing_watchdog_process_is_benign_after_success(self):
        rc, _, _ = self.run_script('full.sh',kill_status=1)
        self.assertEqual(rc,0)

    def test_full_does_not_continue_after_failed_powerup(self):
        rc, events, _ = self.run_script('full.sh','phxctl psp create')
        self.assertEqual(rc,7)
        self.assertFalse(any(e[0]=='mesboot' for e in events))

    def test_full_keeps_watchdog_after_failed_mes_step(self):
        for step in ('gart','mes','kiqsched'):
            with self.subTest(step=step):
                rc, events, _ = self.run_script('full.sh','mesboot '+step)
                self.assertEqual(rc,7)
                self.assertEqual(sum(e[0]=='kill' for e in events),1)

    def test_boot_rejects_full_failure_despite_matching_output(self):
        rc, events, reached = self.run_script('phxboot.sh',boot_full_status=7)
        self.assertEqual(rc,1)
        self.assertFalse(reached)
        self.assertFalse(any(e[0]=='mesboot' for e in events))

    def test_boot_rejects_claim_failure(self):
        rc, _, reached = self.run_script('phxboot.sh','mesboot claim')
        self.assertEqual(rc,1)
        self.assertFalse(reached)

    def test_success_reaches_configuration(self):
        rc, _, reached = self.run_script('phxboot.sh')
        self.assertEqual(rc,0)
        self.assertTrue(reached)

    def test_each_successful_phase_cancels_only_its_own_pid(self):
        rc, events, _ = self.run_script('full.sh')
        self.assertEqual(rc,0)
        targets = [args for name,args in events if name=='kill']
        self.assertEqual(len(targets),2)
        self.assertTrue(all(len(args)==1 and args[0].isdigit() and int(args[0])>0 for args in targets))
        self.assertNotEqual(targets[0],targets[1])

    def test_m2_failure_reboots_without_claiming_or_rearming(self):
        rc, events, reached = self.run_script('phxboot.sh',boot_full_status=7,m2=True)
        self.assertEqual(rc,0)  # m2_fail requests safe fallback reboot and exits.
        self.assertFalse(reached)
        self.assertIn(['shutdown',['-r','now']],events)
        self.assertFalse(any(name=='mesboot' for name,args in events))
        self.assertFalse(any(name=='nvram' and 'phxfb-boot=1' in args for name,args in events))

    def test_arming_failure_reboots_before_release(self):
        for setting in ('nvaccelfb=1','nvaccel_iop=1','nvaccelfb=3','phxagdc=1'):
            with self.subTest(setting=setting):
                rc, events, reached = self.run_script('phxboot.sh','sysctl -w debug.'+setting,m2=True,arming=True)
                self.assertEqual(rc,0)
                self.assertFalse(reached)
                self.assertIn(['shutdown',['-r','now']],events)

    def test_the_panel_is_switched_once(self):
        by_driver, by_tool = ['-w', 'debug.phxfb_dsc120=1'], ['--mode', 'odm2', '--hz', '120', '--dispclk', '480', '--dcfclk', '200',
                                                             '--zstates', '0x0600', '--persist', '--recalibrate', '--quiet']
        for kernel, fail, want in ((False, '', [by_tool]), (True, '', [by_driver]), (True, 'sysctl -w debug.phxfb_dsc120=1', [by_driver, by_tool])):
            with self.subTest(kernel=kernel, fail=fail):
                _, events, reached = self.run_script('phxboot.sh', fail, m2=True, arming=True, kernel=kernel)
                self.assertTrue(reached)
                panel = [args for name, args in events if name == 'panel-tool' or 'debug.phxfb_dsc120=1' in args]
                self.assertEqual(panel, want)
                # before WindowServer is told the panel's refresh rate
                order = [args[-1] for name, args in events if name in ('sysctl', 'panel-tool')]
                self.assertLess(order.index(want[-1][-1]), order.index('debug.phxagdc=1'))


if __name__ == '__main__':
    unittest.main()
