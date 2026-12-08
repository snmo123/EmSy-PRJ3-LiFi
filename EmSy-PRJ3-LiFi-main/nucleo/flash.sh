#!/bin/sh
# ST-LINK 기록: st-flash(stlink) → openocd 순으로 시도.
# NUCLEO는 USB로 꽂으면 NODE_F103RB 드라이브가 생기므로 .bin을 그 드라이브에 복사해도 된다.
BIN=${1:-build/lifi_nucleo.bin}
set -e
if command -v st-flash >/dev/null 2>&1; then
    exec st-flash --reset write "$BIN" 0x08000000
elif command -v openocd >/dev/null 2>&1; then
    exec openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program $BIN 0x08000000 verify reset exit"
else
    for d in /Volumes/NODE_F103RB /media/$USER/NODE_F103RB; do
        if [ -d "$d" ]; then cp "$BIN" "$d/" && sync && echo "copied to $d" && exit 0; fi
    done
    echo "st-flash/openocd 없음, NODE_F103RB 드라이브도 없음" >&2
    exit 1
fi
