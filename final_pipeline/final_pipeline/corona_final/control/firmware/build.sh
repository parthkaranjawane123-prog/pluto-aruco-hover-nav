#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
TAG=v3.9.1
TARGET=PRIMUS_V5
PROJECT=MagisV2
DATE=${FW_DATE:-03-11-2026}
BASE_TIME=11:16:12
ARM_BIN=${ARM_TOOLCHAIN:?set ARM_TOOLCHAIN to the arm-gnu-toolchain-14.2.rel1 folder (arm-none-eabi)}/bin
MIRROR=${MAGISV2_MIRROR:?set MAGISV2_MIRROR to a git clone of DronaAviation/MagisV2}
BASELINE=${BASELINE_BIN:-$HERE/baseline/PRIMUS_V5_3.9.1_release.bin}
WORK=${WORK:-/tmp/elq_fw}
PY=${PY:-"env -u PYTHONPATH python3"}

[ "$(git -C "$MIRROR" rev-parse "$TAG^{commit}")" = 678e1a45a69b132d069ddaa86cec98ba2fc5f3a0 ] || { echo "bad tag" >&2; exit 1; }
rm -rf "$WORK"; mkdir -p "$WORK/shim" "$HERE/hex"
cat > "$WORK/shim/date" <<'EOS'
#!/bin/sh
case "$*" in
  *%d-%m-%Y*) echo "$FW_BUILD_DATE" ;;
  *%H:%M:%S*) echo "$FW_BUILD_TIME" ;;
  *) exec /usr/bin/date "$@" ;;
esac
EOS
chmod +x "$WORK/shim/date"

tree() {
  mkdir -p "$1"
  git -c core.autocrlf=false -C "$MIRROR" archive "$TAG" | tar -x -C "$1"
  if [ "$2" = yes ]; then $PY "$HERE/patch_fw.py" "$1" > /dev/null; fi
}
build() {
  ( cd "$1"; export PATH="$WORK/shim:$ARM_BIN:$PATH" FW_BUILD_DATE="$DATE" FW_BUILD_TIME="$2" LC_ALL=C
    make TARGET="$TARGET" PROJECT="$PROJECT" TARGET_FLAGS="-D$TARGET $3" -j8 > build.log 2>&1 || { tail -40 build.log >&2; exit 1; } )
}
mkbin() { "$ARM_BIN/arm-none-eabi-objcopy" -O binary "$(ls "$1/Build/$TARGET/"*.elf)" "$1/out.bin"; echo "$1/out.bin"; }

echo "1/3 stock v3.9.1"
tree "$WORK/base" no;  build "$WORK/base" $BASE_TIME ""
B=$(mkbin "$WORK/base")
if cmp -s "$B" "$BASELINE"; then echo "   = 2026 baseline binary, byte for byte ($(sha256sum "$B" | cut -c1-16))"
else echo "   differs from the 2026 baseline binary: $(cmp "$B" "$BASELINE" 2>&1 | head -1); sizes $(stat -c%s "$B") / $(stat -c%s "$BASELINE")"; fi
echo "2/3 patched, no -DELQ_ONBOARD: must equal stock"
tree "$WORK/inert" yes; build "$WORK/inert" $BASE_TIME ""
I=$(mkbin "$WORK/inert")
cmp "$B" "$I" && echo "   inert: identical bin"
rm -rf "$WORK/inert"
echo "3/3 elq on stock"
tree "$WORK/elq" yes;  build "$WORK/elq" 12:00:00 "-DELQ_ONBOARD"
cp "$(mkbin "$WORK/elq")" "$HERE/hex/elq_stock_${TARGET}.bin"; cp "$(ls "$WORK/elq/Build/$TARGET/"*.hex)" "$HERE/hex/elq_stock_${TARGET}.hex"
"$ARM_BIN/arm-none-eabi-size" "$(ls "$WORK/elq/Build/$TARGET/"*.elf)" | tail -1 | sed "s|^|   elq size: |"
grep -i "warning" "$WORK/elq/build.log" | grep -i "elq" || true
( cd "$HERE/hex" && sha256sum -b *.bin *.hex > SHA256SUMS )
ls -l "$HERE/hex"
