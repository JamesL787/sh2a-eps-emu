#!/bin/bash
# Reproduces steps 1, 3, 4 and an interruption subset of the UDS-flash integration test (emulator only; nothing is
# sent to any ECU, panda or bus; transport_panda.py is never imported). Exits nonzero on the first failure.
#   ./run_all.sh            all five replays per image (~10 min of replays on an idle 10-core machine)
#   FAST=1 ./run_all.sh     replays uds279 + op279 only
#   DRIVER=stub ./run_all.sh   use the EMU stub driver instead of flash/driver/flashdrv.bin
set -euo pipefail
cd "$(dirname "$0")"
D=$PWD
DRIVER=${DRIVER:-real}
LB=(); [ "$DRIVER" = real ] && LB=(--lock-bits unlocked)   # flashdrv leaves FPROTR alone; model needs a lock-bit answer
OUT=$D/work/run_all; rm -rf "$OUT"; mkdir -p "$OUT"
step() { echo; echo "=== $*"; }

step "1. flash stock -> patched ($DRIVER driver, real KJ01 boot)"
python3 step1_flash.py --dir patch --driver "$DRIVER" "${LB[@]}" --out "$OUT/patch" | grep -E '"(PASS|code_flash_sha256|error|boot_block_touched|writ_cleared)"'
grep -q '"PASS": true' "$OUT/patch/result.json"

[ -n "${FAST:-}" ] && export ONLY="uds279 op279"
step "3. replays on the FLASHED image"
./step3_replays.sh "$OUT/patch/code_flash.bin" "$OUT/r3" flashed
if [ -n "${FAST:-}" ]; then
  python3 - "$OUT/r3" <<'EOF'
import sys, step3_compare as S
S.DRIVES = ("op279", "uds279")
sys.exit(S.main("patched", sys.argv[1], "flashed"))
EOF
else
  python3 step3_compare.py patched "$OUT/r3" flashed
fi

step "4. restore patched -> stock through the same path"
python3 step1_flash.py --dir restore --driver "$DRIVER" "${LB[@]}" --src-img "$OUT/patch/code_flash.bin" \
  --src-df "$OUT/patch/data_flash.bin" --out "$OUT/restore" | grep -E '"(PASS|code_flash_sha256|error)"'
grep -q '"PASS": true' "$OUT/restore/result.json"
./step3_replays.sh "$OUT/restore/code_flash.bin" "$OUT/r4" restored
if [ -n "${FAST:-}" ]; then
  python3 - "$OUT/r4" <<'EOF'
import sys, step3_compare as S
S.DRIVES = ("op279", "uds279")
sys.exit(S.main("stock", sys.argv[1], "restored"))
EOF
else
  python3 step3_compare.py stock "$OUT/r4" restored
fi

step "5. interruption subset ($DRIVER driver)"
[ -f work/timeline_${DRIVER}_typ.json ] || python3 timeline.py --driver "$DRIVER" > /dev/null
python3 campaign.py --driver "$DRIVER" --subset small --jobs 4 --out "$OUT/campaign_small.json" | sed -n '/== summary/,$p'

echo; echo "ALL PASS"
