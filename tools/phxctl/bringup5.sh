#!/bin/bash
# Phoenix GFX power-up in the Linux driver's order: PSP ring, TOC and TMR, the firmware of every engine through
# LOAD_IP_FW, RLC autoload, then the SMU messages that switch GFX on (EnableGfxImu with 1). Firmware from ~/gpu/fw at
# the offsets and sizes of linux-firmware's gc_11_0_1/psp_13_0_4 files. Run as root (phxboot) or as a user with sudo.
# A reboot is armed for 3 minutes in case the PSP hangs and cancelled at the end.
set -euo pipefail
SUDO=""; [ "$(id -u)" = 0 ] || SUDO=sudo
P(){ $SUDO ~/gpu/phxctl/phxctl "$@"; }
# PSP system addresses bypass the IOMMU: reject missing or inconsistent layout before touching hardware.
FB_LAYOUT=$(ioreg -r -c PhxBringup -l -w0)
fb_number(){
    local value
    value=$(sed -n 's/.*"'"$1"'" = \([0-9][0-9]*\)$/\1/p' <<<"$FB_LAYOUT")
    [[ $value =~ ^[0-9]{1,15}$ ]] || { echo "invalid or missing $1" >&2; return 1; }
    printf '%s' "$((10#$value))"
}
FB_PHYS=$(fb_number phx-fb-phys)
FB_MC=$(fb_number phx-fb-mc-base)
FB_SIZE=$(fb_number phx-fb-size)
FB_APER=$(fb_number phx-fb-aper-len)
if (( FB_PHYS == 0 || FB_MC == 0 || (FB_PHYS & 0xffffff) || (FB_MC & 0xffffff) ||
      FB_SIZE < 0xc000000 || FB_APER < 0xc000000 )); then
    echo "framebuffer layout cannot contain a 64 MiB TMR at offset 128 MiB" >&2
    exit 1
fi
BOOTFB=0
if grep -q '"phx-bootfb-bytes" =' <<<"$FB_LAYOUT"; then
    BOOTFB=$(fb_number phx-bootfb-bytes)
fi
# PSP ring + cmd + fence (36 KiB): 1 MiB above the boot console's last MiB, never below 17 MiB (Firebat),
# and below the SDMA/GART/MES structures starting at 32 MiB.
RING_OFF=$(( ((BOOTFB + 0xFFFFF) & ~0xFFFFF) + 0x100000 ))
if (( RING_OFF < 0x1100000 )); then
    RING_OFF=0x1100000
fi
if (( RING_OFF + 0x9000 > 0x2000000 )); then
    echo "boot console ($BOOTFB bytes) leaves no room for the PSP ring below 32 MiB: boot a smaller GOP mode" >&2
    exit 1
fi
TOC_MC=$((FB_MC + 0x4000000))
TMR_MC=$((FB_MC + 0x8000000))
TMR_PHYS=$((FB_PHYS + 0x8000000))
# Every image in loading order: file, offset and size in it, PSP firmware type, place in fw_buf
FWDIR=~/gpu/fw
FW=(
    "$FWDIR/gc_11_0_1_pfp.bin 256 263168 2 0x000000"
    "$FWDIR/gc_11_0_1_me.bin 256 263168 1 0x100000"
    "$FWDIR/gc_11_0_1_mec.bin 256 267008 4 0x200000"
    "$FWDIR/sdma_6_0_1.bin 256 17408 71 0x380000"
    "$FWDIR/sdma_6_0_1.bin 17664 16896 72 0x3C0000"
    "$FWDIR/gc_11_0_1_mes_2.bin 256 135648 33 0x400000"
    "$FWDIR/gc_11_0_1_mes_2.bin 135904 131072 34 0x440000"
    "$FWDIR/gc_11_0_1_mes1.bin 256 104272 81 0x480000"
    "$FWDIR/gc_11_0_1_mes1.bin 104528 131072 82 0x4C0000"
    "$FWDIR/gc_11_0_1_imu.bin 256 66048 68 0x500000"
    "$FWDIR/gc_11_0_1_imu.bin 66304 66048 69 0x600000"
    "$FWDIR/gc_11_0_1_rlc.bin 25344 2560 20 0x700000"
    "$FWDIR/gc_11_0_1_rlc.bin 27904 21104 21 0x720000"
    "$FWDIR/gc_11_0_1_rlc.bin 49008 66048 26 0x800000"
    "$FWDIR/gc_11_0_1_rlc.bin 115056 33280 48 0x840000"
    "$FWDIR/gc_11_0_1_rlc.bin 148336 8704 25 0x880000"
    "$FWDIR/gc_11_0_1_rlc.bin 256 25088 8 0x300000"
)
# A copy of them in the kernel, which brings the GPU up from it by itself after a sleep that cut the power (S4)
snapshot(){
    local args=("$FWDIR/psp_13_0_4_toc.bin" 256 2304 0xFFFF 0x0) f
    for f in "${FW[@]}"; do args+=($f); done
    P fwsnap "$([ -e /Users/Shared/gpu/phxboot-no-sdma ] && echo 1 || echo 0)" "${args[@]}"
}
echo "== watchdog: reboot in 3 min unless cancelled =="
WATCHDOG_PID=$($SUDO bash -c 'nohup shutdown -r +3 </dev/null >/dev/null 2>&1 & echo $!')
# For the refusals below only: the PSP has answered and the GPU is untouched beyond it, so no reboot is needed, and one
# would only meet the same refusal on every boot. Any other failure leaves the reboot armed.
refuse(){
    echo "$1" >&2
    $SUDO /bin/kill "$WATCHDOG_PID" 2>/dev/null || true
    exit 1
}
# "kernel": the same bring-up, but run by PhxBringup, up to and including full.sh's part. On a failure the reboot stays armed.
if [ "${1:-}" = kernel ]; then
    snapshot
    P gpuboot
    $SUDO /bin/kill "$WATCHDOG_PID" 2>/dev/null || true
    exit 0
fi
P psp destroy >/dev/null 2>&1 || true
P psp create "$(printf '0x%x' "$RING_OFF")" >/dev/null
P stage "$FWDIR/psp_13_0_4_toc.bin" 256 2304 0x0 >/dev/null
P raw 0x20 "$((TOC_MC & 0xffffffff))" "$((TOC_MC >> 32))" 0x900 0 0 0 >/dev/null
# The TMR size the PSP asks for: LOAD_TOC's resp.tmr_size (psp_gfx_resp +16; the response sits at +864 in the command
# buffer, ring + 16 KiB), as Linux psp_load_toc. 64 MiB on the Firebat; 74 MiB (0x4A00000) on the Redmi Book Pro 15
# 2023, where a 64 MiB TMR made the PSP place firmware past its end and refuse IMU_I (status 0xffff000b), after which
# the SMU never answered EnableGfxImu (2026-11-20, Linux trace: "reserve 0x4a00000 ... for PSP TMR").
TMR_HEX=$(P vram "$(printf '0x%x' $((RING_OFF + 0x4000 + 864 + 16)))" 1 | awk '/^vram\+/{print $2}')
[[ $TMR_HEX =~ ^[0-9a-f]{8}$ ]] || refuse "LOAD_TOC response unreadable: stopping before SETUP_TMR"
TMR_SIZE=$((16#$TMR_HEX))
# PHX_VRAM_TMR_CAP is 128 MiB, and the TMR must end inside the carve-out
if (( TMR_SIZE < 0x400000 || TMR_SIZE > 0x8000000 || (TMR_SIZE & 0xfff) || 0x8000000 + TMR_SIZE > FB_SIZE )); then
    refuse "LOAD_TOC gave an implausible TMR size 0x$TMR_HEX: stopping before SETUP_TMR"
fi
printf '== TMR: 0x%x bytes at MC 0x%x (LOAD_TOC) ==\n' "$TMR_SIZE" "$TMR_MC"
P raw 0x5 "$((TMR_MC & 0xffffffff))" "$((TMR_MC >> 32))" "$(printf '0x%x' "$TMR_SIZE")" 0x2 \
    "$((TMR_PHYS & 0xffffffff))" "$((TMR_PHYS >> 32))" >/dev/null
echo "== load firmware =="
L(){ P loadfw "$@" 2>&1 | grep loadfw >> ~/gpu/fwaddr.log; }
: > ~/gpu/fwaddr.log
for f in "${FW[@]}"; do L $f; done
# A firmware the PSP refused (IMU above all) leaves the SMU waiting forever on EnableGfxImu, and then it answers no
# message until the next power cycle: stop here instead. phxctl fails on its own when a load is refused, this also holds
# with an older one that did not.
if [ "$(grep -c loadfw ~/gpu/fwaddr.log)" -ne 17 ] ||
   grep -E 'kr 0x0*[1-9a-f]|status 0x0*[1-9a-f]' ~/gpu/fwaddr.log >&2; then
    refuse "firmware load failed: stopping before AUTOLOAD_RLC"
fi
echo "== AUTOLOAD_RLC =="
P autoload
echo "== SMU 0x3, 0x2, EnableGfxImu(param=1) (linux order) =="
P smu 0x3 0 | tail -1
P smu 0x2 0 | tail -1
P smu 0x16 1 | tail -1
sleep 2
P regs 0xee7e 0x21a0 0x2004 0x263e
snapshot || echo "the kernel keeps no firmware: the GPU will not come back after a sleep that cuts its power"
$SUDO /bin/kill "$WATCHDOG_PID" 2>/dev/null || true
echo "watchdog cancelled"
