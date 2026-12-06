#!/bin/bash
# Step 3/4 replays: run the five reference drives on IMG (a FLASHED code-flash dump) in parallel.
#   step3_replays.sh IMG OUTDIR [TAG] [EEPROM]
# Emulator only (replay.py reads a captured drive; nothing is sent anywhere).
set -u
IMG=$1; OUT=$2; TAG=${3:-flashed}
# Inputs (mazda/flash/inputs.py): SH2A_DATA = directory with the drive pickles <drive>.pkl, SH2A_SRAM_DUMP, SH2A_EEPROM.
AC=${SH2A_DATA:?set SH2A_DATA}
EMU=$(cd "$(dirname "$0")/../../../.." && pwd)
SRAM=${SH2A_SRAM_DUMP:?set SH2A_SRAM_DUMP}
EEP=${4:-${SH2A_EEPROM:?set SH2A_EEPROM}}
mkdir -p "$OUT"
pids=()
for spec in auth29b:125 uds279:24 stock29:181 stock2a:120 op279:60; do
  d=${spec%%:*}; dur=${spec##*:}
  [ -n "${ONLY:-}" ] && [[ " $ONLY " != *" $d "* ]] && continue
  drive="$AC/$d.pkl"
  ( cd "$EMU" && python3 sh2a_emu/replay.py "$drive" --target mazda-cx5 --img "$IMG" --sram-init "$SRAM" \
      --eeprom "$EEP" --start 0 --dur "$dur" --out "$OUT/r_${TAG}_$d.pkl" > "$OUT/r_${TAG}_$d.log" 2>&1 ) &
  pids+=($!)
done
rc=0
for p in "${pids[@]}"; do wait "$p" || rc=1; done
exit $rc
