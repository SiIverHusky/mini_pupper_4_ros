#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Make the learned walker and get-up fit this robot's calibration. Run it once per robot on its Raspberry Pi, before the
# first start, and again after a servo is recalibrated or a leg remounted:
#   bash calibrate_robot.sh
#   OFFSETS=offsets.json bash calibrate_robot.sh     # from an offsets file instead of the servo board (no robot needed)
# Why: each robot's servo zero offsets are stored on its servo board. The released policies carry the calibration of the
# robot they were made on, and the driver refuses to arm when this robot's offsets differ from it by more than 1 deg.
# The policies' networks stay the same; only their joint bounds are written again for this robot's stand.
# Steps:
#   1. read the offsets from the servo board (python3 -m mp4_rl.deploy.mp4link offsets --json). THE LEGS MOVE: the read
#      opens a link session, and when it ends the board stands the robot up by itself about 2 s later. Put the robot on
#      its stand or on the floor, hands clear. The servo port must be free: no start, no mp4-robot service;
#   2. make this robot's calibration file (sku2_contract.json) from the released one and the offsets;
#   3. export the released walker and get-up again for it (python3 -m mp4_rl.common.export), and run the runner's check
#      on each (python3 -m mp4_rl.deploy.runner check);
#   4. compare each joint's range with the range the policy was trained with: PASS, WARN (some range lost, within the
#      limit), FAIL (more lost: remount that joint's horn and calibrate again). Limits: walker 5 deg; get-up 40 deg on the
#      hips and knees, 20 deg on the FL hip, 5 deg on the abductions;
#   5. write everything to CALIBRATED (default ~/.config/mini_pupper_4/policies): walker/, getup/, sku2_contract.json,
#      offsets.json, report.md, report.json, log.txt. start_robot.sh then uses it when POLICIES is not given.
# Exit 0: every check passed (WARN allowed); 1: a check failed (see report.md; the folder is written all the same);
# 2: refused, nothing written to CALIBRATED.
# Settings (environment):
#   OFFSETS=FILE   the offsets from this file (the one `mp4link offsets --json` writes), not from the board
#   YES=1          no confirmation before the board read           FORCE=1   replace an existing CALIBRATED folder
#   PORT           the servo port (default /dev/ttyAMA0)            CALIBRATED  the output folder
#   MAX_LOSS_DEG (default 5), MAX_LOSS_GETUP_DEG (default 40), MAX_LOSS_GETUP_FL_HIP_DEG (default 20): the range limits
# Needs the mp4-rl and mp4-sim Python packages and MuJoCo (install_robot.sh installs them).
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); . "$HERE/start_robot_lib.sh"
fail() { say "REFUSED: $*"; exit 2; }        # every refusal here exits 2 (the lib's checks call fail too)
PY() { python3 -B "$@"; }
HELP() { PY "$HERE/calibrate_robot.py" "$@"; }
MAX_LOSS_DEG=${MAX_LOSS_DEG:-5}
MAX_LOSS_GETUP_DEG=${MAX_LOSS_GETUP_DEG:-40}
MAX_LOSS_GETUP_FL_HIP_DEG=${MAX_LOSS_GETUP_FL_HIP_DEG:-20}

PY -c "import numpy, mujoco, mp4_rl, mp4_sim" 2>/dev/null \
  || fail "python3 needs numpy, mujoco, mp4_rl and mp4_sim (run install_robot.sh): $(PY -c 'import numpy, mujoco, mp4_rl, mp4_sim' 2>&1 | tail -1)"
{ read -r REL_W; read -r REL_G; } < <(HELP released)
BASE=$REL_W/sku2_contract.json
for f in "$REL_W/policy.npz" "$REL_G/policy.npz" "$BASE"; do [ -f "$f" ] || fail "$f missing: is mp4_rl installed whole?"; done
cmp -s "$BASE" "$REL_G/sku2_contract.json" || fail "the released walker and get-up carry different calibrations"
if [ -e "$CALIBRATED" ] && [ "${FORCE:-0}" != 1 ]; then
  fail "$CALIBRATED exists (FORCE=1 replaces it; start_robot.sh uses it now)"
fi
if [ -n "${OFFSETS:-}" ]; then
  [ -f "$OFFSETS" ] || fail "no file $OFFSETS"
fi

mkdir -p "$(dirname "$CALIBRATED")"
WORK=$CALIBRATED.incomplete              # built here, moved to CALIBRATED once complete
rm -rf -- "$WORK"; mkdir -p "$WORK"
LOG=$WORK/log.txt; : > "$LOG"
step() {   # TITLE COMMAND...: run it, its output into the log; its exit code
  { echo "### $1"; shift; echo "\$ $*"; } >> "$LOG"
  "$@" >> "$LOG" 2>&1; local rc=$?; echo "exit $rc" >> "$LOG"; return $rc
}
show() { sed -n "/^### $1/,/^exit/p" "$LOG" | sed '1,2d;$d'; }   # TITLE: that step's output, from the log
broke() { say "REFUSED: $1 (log: $LOG)"; tail -15 "$LOG"; exit 2; }
say "released policies (mp4_rl $(PY -c 'import importlib.metadata as m; print(m.version("mp4-rl"))' 2>/dev/null)): $REL_W, $REL_G" | tee -a "$LOG"

if [ -n "${OFFSETS:-}" ]; then
  cp -- "$OFFSETS" "$WORK/offsets.json"
  say "offsets from $OFFSETS (the servo board is not read)"
else
  servo_port_free
  echo "Reading the offsets from the servo board: THE LEGS MOVE. The legs go limp while the board is read, and about 2 s"
  echo "after the read the board stands the robot up by itself. Put the robot on its stand or on the floor, hands clear."
  if [ "${YES:-0}" != 1 ]; then
    [ -t 0 ] || fail "no terminal to confirm the board read: YES=1 confirms it"
    read -r -p "Enter to read the offsets, Ctrl-C to stop: " _ || fail "not confirmed"
  fi
  step "offsets from the servo board" PY -m mp4_rl.deploy.mp4link --port "$PORT" offsets --json "$WORK/offsets.json" \
    || broke "the offsets could not be read from $PORT"
  show "offsets from the servo board"
fi

step "offsets file against the released calibration" HELP inspect "$WORK/offsets.json" --base "$BASE"; RC=$?
show "offsets file against the released calibration"
[ $RC = 0 ] || broke "the offsets file is refused"
NOTE="$(hostname): $(PY -c "import json,sys; print(json.load(open(sys.argv[1])).get('source','')[:160])" "$WORK/offsets.json")"
step "calibration file" HELP contract "$WORK/offsets.json" --base "$BASE" --note "$NOTE" --out "$WORK/sku2_contract.json" \
  || broke "the calibration file could not be made"
for k in walker getup; do
  src=$REL_W; [ $k = getup ] && src=$REL_G
  step "export $k for this calibration" PY -m mp4_rl.common.export --from-policy "$src" "$WORK/$k" \
    --contract "$WORK/sku2_contract.json" || broke "the $k export failed"
done
for k in walker getup; do
  { echo "\$ python3 -m mp4_rl.deploy.runner check --policy $k"; PY -m mp4_rl.deploy.runner check --policy "$WORK/$k" 2>&1
    echo "exit $?"; } > "$WORK/check_$k.txt"
  { echo "### runner check: $k"; cat "$WORK/check_$k.txt"; } >> "$LOG"
done
step "report" HELP report --name "$(hostname)" --offsets "$WORK/offsets.json" --contract "$WORK/sku2_contract.json" \
  --released-walker "$REL_W" --released-getup "$REL_G" \
  --released-walker-label "mp4_rl skills/walker/policies/sku2" --released-getup-label "mp4_rl skills/getup/policies/sku2" \
  --walker "$WORK/walker" --getup "$WORK/getup" --check-walker "$WORK/check_walker.txt" --check-getup "$WORK/check_getup.txt" \
  --out-md "$WORK/report.md" --out-json "$WORK/report.json" --max-loss-deg "$MAX_LOSS_DEG" \
  --max-loss-getup-deg "$MAX_LOSS_GETUP_DEG" --max-loss-getup-fl-hip-deg "$MAX_LOSS_GETUP_FL_HIP_DEG"
RC=$?
[ -f "$WORK/report.json" ] || broke "no report was written"
rm -f "$WORK/check_walker.txt" "$WORK/check_getup.txt"    # their output is in report.md and log.txt
rm -rf -- "$CALIBRATED"; mv -- "$WORK" "$CALIBRATED"; LOG=$CALIBRATED/log.txt

echo
show "report"
for k in walker getup; do
  echo "runner check $k: exit $(sed -n "/^### runner check: $k/,/^exit/p" "$CALIBRATED/log.txt" | sed -n 's/^exit //p')"
done
echo "written: $CALIBRATED (report.md, log.txt)"
echo "start_robot.sh uses these policies from now on (POLICIES= picks the packaged ones)."
[ $RC = 0 ] || echo "A check FAILED: read report.md before walking (a joint above may need remounting)."
exit $RC
