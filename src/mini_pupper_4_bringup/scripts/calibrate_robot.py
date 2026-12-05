#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Helper for calibrate_robot.sh: this robot's calibration file, and the report on the policies exported for it.

    calibrate_robot.py released                                   # the released walker and get-up folders (two lines)
    calibrate_robot.py inspect OFFSETS --base CONTRACT            # the offsets file checked, against the released calibration
    calibrate_robot.py contract OFFSETS --base CONTRACT --note TEXT --out FILE   # this robot's calibration file
    calibrate_robot.py report ...                                 # the report (see calibrate_robot.sh)

Needs numpy and the installed mp4_rl and mp4_sim packages; nothing here opens the servo port.

The range check. A policy's decoder bounds are, per servo, the potentiometer track ends 20 deg inside, intersected with the
measured physical ranges (abductions, knee - thigh), around the calibrated stand. The physical ranges were measured on one
unit and are kept, so a new calibration changes the bounds only through the track ends: where a joint's stand sits along
its servo's track. Per servo the report compares the new bounds with the released ones inside the window the policy can
command (its band about the stand, plus the walker's abduction stand offset):
  loss  the part of the released bounds this robot cannot reach (the policy learned to go there);
  gain  room the new bounds allow that the released ones clamped (the policy never moved there in training).
"""
from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import re
import sys
from pathlib import Path

import numpy as np

SERVO_NAMES = [f"{leg} {j}" for leg in ("FR", "FL", "RR", "RL") for j in ("abduction", "hip", "knee")]
OFFSET_LIMIT_DEG = 120.0          # the servo board stores offsets up to +-120 deg
OFFSET_REFUSE_DEG = 1.0           # the runner refuses to arm above this difference (mp4_rl.deploy.runner)
TOL_DEG = 0.5                     # below this a loss or a gain is rounding
CENTRE_TICK = 511


def sha(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def offset_ticks(offsets_deg) -> np.ndarray:
    """mp4link's formula (mp4_rl.deploy.mp4link.cli.offset_ticks), here so that no serial module is needed."""
    off = np.asarray(offsets_deg, dtype=np.float32)
    return CENTRE_TICK + np.trunc(off * np.float32(10240.0) / np.float32(3100.0)).astype(int)


def ticks_to_dd(ticks) -> np.ndarray:
    t = np.asarray(ticks, dtype=np.float32)
    return np.trunc(np.float32(3100.0) - t * np.float32(3100.0) / np.float32(1024.0)).astype(int)


def check_formulas() -> None:
    """The copies above against mp4link's, when mp4link imports (it needs pyserial)."""
    try:
        from mp4_rl.deploy.mp4link import cli
    except Exception:                                    # noqa: BLE001  (no pyserial: the copies stand)
        return
    x = np.linspace(-120, 120, 2401)
    assert np.array_equal(cli.offset_ticks(x), offset_ticks(x)) and np.array_equal(cli.ticks_to_dd(offset_ticks(x)),
                                                                                    ticks_to_dd(offset_ticks(x)))


def load_offsets(path) -> dict:
    try:
        d = json.loads(Path(path).read_text())
    except (OSError, ValueError) as exc:
        raise SystemExit(f"{path}: not a readable JSON file ({exc})")
    for k in ("offsets_deg", "offsets_stored", "stand_dd", "stand_ticks"):
        if not isinstance(d, dict) or not isinstance(d.get(k), list) or len(d[k]) != 12:
            raise SystemExit(f"{path}: 12 values of {k!r} expected (the file `mp4link offsets --json` writes)")
    return d


# ---------------------------------------------------------------------------------------------------- released, inspect
def cmd_released(_a) -> int:
    import mp4_rl
    root = Path(mp4_rl.__file__).parent / "skills"
    print(root / "walker" / "policies" / "sku2")
    print(root / "getup" / "policies" / "sku2")
    return 0


def cmd_inspect(a) -> int:
    """Refuse an offsets file the export cannot use; say how far it is from the released calibration."""
    check_formulas()
    d = load_offsets(a.offsets)
    try:
        offs = np.array(d["offsets_deg"], dtype=float)
    except (TypeError, ValueError):
        raise SystemExit(f"{a.offsets}: offsets_deg must be 12 numbers")
    base = np.array(json.loads(Path(a.base).read_text())["offsets_deg"], dtype=float)
    bad = []
    if not all(d["offsets_stored"]):
        bad.append(f"not every offset is stored on the robot: servos "
                   f"{[i + 1 for i, s in enumerate(d['offsets_stored']) if not s]} unset: calibrate them first")
    if not np.all(np.isfinite(offs)) or np.any(np.abs(offs) > OFFSET_LIMIT_DEG):
        bad.append(f"offsets outside +-{OFFSET_LIMIT_DEG:g} deg: {offs.tolist()}")
    else:
        ticks = offset_ticks(offs)
        if ticks.tolist() != list(d["stand_ticks"]) or ticks_to_dd(ticks).tolist() != list(d["stand_dd"]):
            bad.append("the file's stand_ticks / stand_dd are not the ones its offsets give: not a file mp4link wrote?")
    diff = offs - base
    print("servo           released  robot    diff")
    for i in range(12):
        print(f"{i + 1:2d} {SERVO_NAMES[i]:<12s}{base[i]:7.2f} {offs[i]:7.2f} {diff[i]:+7.2f}")
    print(f"largest difference {np.abs(diff).max():.2f} deg (the driver refuses to arm above {OFFSET_REFUSE_DEG:g})")
    if np.abs(diff).max() <= 1e-3:
        print("the same as the released calibration: the packaged policies already fit this robot")
    for b in bad:
        print("REFUSED:", b)
    return 1 if bad else 0


# ---------------------------------------------------------------------------------------------------- contract
def build_contract(base_path, offsets, note: str) -> dict:
    """The new calibration's JSON from the base file and the robot's offsets (mini_pupper_4_rl tools/make_contract.py)."""
    from mp4_rl.common.policy import ACTION_SIZE, Contract
    base = Contract.load(base_path)
    new = np.asarray(offsets, dtype=float)
    if new.shape != (ACTION_SIZE,):
        raise ValueError(f"12 offsets expected, got {new.shape}")
    ticks = dataclasses.replace(base, offsets_deg=new).ticks_from_servo_deg(np.zeros(ACTION_SIZE))
    d = json.loads(Path(base_path).read_text())
    d["earlier_calibrations"] = d.get("earlier_calibrations", []) + [
        {"sha256": sha(base_path), "note": note, "offsets_deg": [float(v) for v in base.offsets_deg]}]
    d.update(offsets_deg=[float(v) for v in new], stand_dd=[int(v) for v in base.dd_from_ticks(ticks)],
             stand_ticks=[int(v) for v in ticks], calibration=note)
    return d


def cmd_contract(a) -> int:
    from mp4_rl.common.policy import Contract
    robot = load_offsets(a.offsets)
    if not all(robot["offsets_stored"]):
        raise SystemExit(f"refused: not every offset is stored on the robot: {robot['offsets_stored']}")
    d = build_contract(a.base, robot["offsets_deg"], a.note)
    if robot["stand_dd"] != d["stand_dd"] or robot["stand_ticks"] != d["stand_ticks"]:
        raise SystemExit(f"refused: the robot's stand {robot['stand_dd']} / {robot['stand_ticks']} is not the one derived "
                         f"here {d['stand_dd']} / {d['stand_ticks']}")
    Path(a.out).write_text(json.dumps(d, indent=1) + "\n")
    Contract.load(a.out)
    print(f"wrote {a.out}\nsha256 {sha(a.out)}\noffsets_deg {d['offsets_deg']}\nstand_dd {d['stand_dd']}")
    return 0


# ---------------------------------------------------------------------------------------------------- report
def meta_of(folder) -> dict:
    return json.loads(str(np.load(Path(folder) / "policy.npz", allow_pickle=False)["meta"]))


def parse_check(path) -> dict:
    """`runner check` output: the exit code and each check's verdict."""
    text = Path(path).read_text()
    m = re.search(r"^exit (\d+)$", text, re.M)
    out = {"exit": int(m.group(1)) if m else None, "lines": text, "checks": {}}
    for key, pat in (("fixtures", r"^fixtures: .*\((ok|FAIL)"), ("calibration", r"^calibration: (ok|FAIL)"),
                     ("robot", r"^robot: (ok|FAIL)"), ("inputs", r"^inputs: \d+ \((ok|FAIL)"),
                     ("band and bounds", r"^kind .*\((ok|FAIL)"), ("decoder self-test", r"^decoder self-test .*: (ok|FAIL)")):
        mm = re.search(pat, text, re.M)
        out["checks"][key] = "PASS" if mm and mm.group(1) == "ok" else "FAIL"
    return out


def window_rel_deg(meta: dict) -> tuple[np.ndarray, np.ndarray]:
    """Per servo, the physical rel (deg about the calibrated stand) the policy can command before the bounds: its band,
    shifted by the abduction stand offset."""
    from mp4_rl.common.policy import policy_band_deg, policy_stand_offset_deg, stand_offset_rel
    band = policy_band_deg(meta)
    off = np.degrees(stand_offset_rel(policy_stand_offset_deg(meta)))
    return off - band, off + band


def range_rows(rel_meta: dict, new_meta: dict, contract, max_loss) -> list[dict]:
    """max_loss: deg, one for every servo or a list of 12."""
    from mp4_rl.common.policy import policy_bounds
    rb, nb = policy_bounds(rel_meta), policy_bounds(new_meta)
    stand = np.asarray(contract.stand_rel_rad, dtype=float)
    r_lo, r_hi = np.degrees(rb.lo - stand), np.degrees(rb.hi - stand)
    n_lo, n_hi = np.degrees(nb.lo - stand), np.degrees(nb.hi - stand)
    w_lo, w_hi = window_rel_deg(rel_meta)
    need_lo, need_hi = np.maximum(r_lo, w_lo), np.minimum(r_hi, w_hi)
    use_lo, use_hi = np.maximum(n_lo, w_lo), np.minimum(n_hi, w_hi)
    loss_lo, loss_hi = np.maximum(0, use_lo - need_lo), np.maximum(0, need_hi - use_hi)
    gain_lo, gain_hi = np.maximum(0, need_lo - use_lo), np.maximum(0, use_hi - need_hi)
    signs = np.asarray(contract.signs, dtype=float)
    rows = []
    limit = np.broadcast_to(np.asarray(max_loss, dtype=float), (12,))
    for i in range(12):
        loss = max(loss_lo[i], loss_hi[i])
        gain = max(gain_lo[i], gain_hi[i])
        verdict = "FAIL" if loss > limit[i] else "WARN" if loss > TOL_DEG else "PASS"
        note = ""
        if loss > TOL_DEG:
            # shifting the servo's track by D (rel deg) needs an offset change of -sign * D (servo deg)
            shift = loss_hi[i] if loss_hi[i] > loss_lo[i] else -loss_lo[i]
            spare = (need_lo[i] - n_lo[i]) if shift > 0 else (n_hi[i] - need_hi[i])   # room on the other side
            d_off = -signs[i] * shift
            end = "high" if shift > 0 else "low"
            note = (f"{loss:.1f} deg of the released range lost at the {end} end (rel); the offset must move by "
                    f"{d_off:+.1f} deg or more (to {contract.offsets_deg[i] + d_off:+.1f})")
            if spare + TOL_DEG < abs(shift):
                note += f"; but the other side has only {max(spare, 0):.1f} deg spare"
        elif gain > TOL_DEG:
            note = f"{gain:.1f} deg wider than trained (the decoder clamped there in training)"
        rows.append({"servo": i + 1, "name": SERVO_NAMES[i], "released_lo": r_lo[i], "released_hi": r_hi[i],
                     "new_lo": n_lo[i], "new_hi": n_hi[i], "window_lo": w_lo[i], "window_hi": w_hi[i],
                     "loss_lo": loss_lo[i], "loss_hi": loss_hi[i], "gain_lo": gain_lo[i], "gain_hi": gain_hi[i],
                     "verdict": verdict, "note": note})
    return rows


def md_table(head, rows) -> str:
    out = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def f1(x) -> str:
    return f"{x:+.1f}"


def cmd_report(a) -> int:
    from mp4_rl.common.policy import TRACK_DD, Contract, calibration_refusal, policy_bounds
    robot = load_offsets(a.offsets)
    c = Contract.load(a.contract)
    base = Contract.load(Path(a.released_walker) / "sku2_contract.json")
    offs = np.array(robot["offsets_deg"], dtype=float)
    lines = [f"# Policy calibration: {a.name}", "",
             f"- offsets file: `{Path(a.offsets).name}` (sha256 {sha(a.offsets)[:12]}): {robot.get('source', '')}",
             f"- calibration made: `sku2_contract.json` sha256 {sha(a.contract)[:12]} (base: the released "
             f"{sha(Path(a.released_walker) / 'sku2_contract.json')[:12]})",
             f"- policies re-exported from: `{a.released_walker_label}`, `{a.released_getup_label}`", ""]
    verdicts: dict[str, str] = {}

    # --- the stand along each servo's track
    diff = offs - base.offsets_deg
    rows = []
    for i in range(12):
        dd = int(c.stand_dd[i])
        rows.append([i + 1, SERVO_NAMES[i], f"{base.offsets_deg[i]:+.2f}", f"{offs[i]:+.2f}", f"{diff[i]:+.2f}",
                     int(base.stand_dd[i]), dd, f"{(dd - TRACK_DD[0]) / 10:.1f}", f"{(TRACK_DD[1] - dd) / 10:.1f}"])
    lines += ["## The stand along each servo's potentiometer track", "",
              "Track 0..3100 dd (310 deg); the bounds stay 20 deg inside its ends, the runner's targets 15 deg.", "",
              md_table(["servo", "joint", "released offset", "robot offset", "diff deg", "released stand dd",
                        "robot stand dd", "deg to dd 0", "deg to dd 3100"], rows), ""]
    stored = all(robot["offsets_stored"])
    off_ok = stored and np.abs(offs - c.offsets_deg).max() <= OFFSET_REFUSE_DEG
    verdicts[f"robot offsets = new calibration (the driver's check, {OFFSET_REFUSE_DEG:g} deg)"] = \
        "PASS" if off_ok else "FAIL"
    verdicts["robot stand = new calibration's stand"] = \
        "PASS" if list(robot["stand_dd"]) == [int(v) for v in c.stand_dd] else "FAIL"

    # --- runner check
    checks = {k: parse_check(p) for k, p in (("walker", a.check_walker), ("getup", a.check_getup))}
    lines += ["## `runner check`", ""]
    for k, ck in checks.items():
        lines += [f"### {k}: exit {ck['exit']}", "", "```", ck["lines"].rstrip(), "```", ""]
        for name, v in ck["checks"].items():
            verdicts[f"{k}: runner check: {name}"] = v
        verdicts[f"{k}: runner check exit 0"] = "PASS" if ck["exit"] == 0 else "FAIL"

    # --- meta: what changed against the released folders
    lines += ["## What the re-export changed in each policy's meta", ""]
    metas = {}
    for k, rel_dir, new_dir in (("walker", a.released_walker, a.walker), ("getup", a.released_getup, a.getup)):
        rm, nm = meta_of(rel_dir), meta_of(new_dir)
        metas[k] = (rm, nm)
        changed = sorted(x for x in set(rm) | set(nm) if rm.get(x) != nm.get(x))
        rb, nb = rm["bounds"], nm["bounds"]
        bchanged = sorted(x for x in set(rb) | set(nb) if rb.get(x) != nb.get(x))
        ichanged = sorted(x for x in set(rb["info"]) | set(nb["info"]) if rb["info"].get(x) != nb["info"].get(x))
        same_bytes = json.dumps(rb, sort_keys=True) == json.dumps(nb, sort_keys=True)
        d_rel = np.load(Path(rel_dir) / "policy.npz", allow_pickle=False)
        d_new = np.load(Path(new_dir) / "policy.npz", allow_pickle=False)
        arrays_same = sorted(d_rel.files) == sorted(d_new.files) and all(
            np.array_equal(d_rel[f], d_new[f]) for f in d_rel.files if f != "meta")
        lines += [f"- {k}: meta keys changed {changed}; bounds keys changed {bchanged} (info: {ichanged}); "
                  f"bounds identical to the released: {same_bytes}; network, scale and fixtures identical: {arrays_same}"]
        verdicts[f"{k}: network and fixtures unchanged"] = "PASS" if arrays_same else "FAIL"
        verdicts[f"{k}: bounds made for this calibration's stand"] = \
            "PASS" if calibration_refusal(nm, c) is None else "FAIL"
        for key in ("calf_range", "hip_envelope", "tendon_coefs"):
            verdicts[f"{k}: {key} unchanged (physical, not calibration)"] = "PASS" if rb.get(key) == nb.get(key) else "FAIL"
        verdicts[f"{k}: limits file unchanged"] = \
            "PASS" if rb["info"]["limits_sha256"] == nb["info"]["limits_sha256"] else "FAIL"
    lines.append("")
    pair = sha(Path(a.walker) / "sku2_contract.json") == sha(Path(a.getup) / "sku2_contract.json")
    verdicts["walker and get-up carry the same calibration"] = "PASS" if pair else "FAIL"

    # --- bounds and range
    all_rows = {}
    for k, (rm, nm) in metas.items():
        # The get-up's tolerance per joint was measured in simulation: the FL hip (servo 5) needs its range most (20 deg
        # lost: no change; 40 deg: a slower get-up); every other hip and knee gets up with 40 deg lost on all of them at
        # once; the abductions were not measured. The walker's commands stay inside its +-60 deg band: kept strict.
        if k == "getup":
            max_loss = [a.max_loss_deg if s_ % 3 == 0 else a.max_loss_getup_deg for s_ in range(12)]
            max_loss[4] = a.max_loss_getup_fl_hip_deg
        else:
            max_loss = a.max_loss_deg
        rows = range_rows(rm, nm, c, max_loss)
        lim_txt = (f"{a.max_loss_deg:g} (abductions), {a.max_loss_getup_fl_hip_deg:g} (FL hip), {a.max_loss_getup_deg:g} "
                   "(other hips and knees)") if k == "getup" else f"{a.max_loss_deg:g}"
        all_rows[k] = rows
        lines += [f"## {k}: decoder bounds, deg about the calibrated stand (servo-relative)", "",
                  f"Window = what the policy can command before the bounds (band {policy_bounds(rm).mode}"
                  f"{', abduction stand offset ' + str(rm.get('stand_offset_abd_deg')) + ' deg outward' if rm.get('stand_offset_abd_deg') else ''}). "
                  f"Loss/gain counted inside the window. PASS: loss <= {TOL_DEG:g}; WARN: <= {lim_txt}; "
                  "FAIL above (the knee servo's targets are further clamped by the knee-thigh range, unchanged). "
                  "A loss is where the new decoder clamps and the released one did not: an upper bound on what matters, "
                  "since how much of that range the policy actually commands was not measured. "
                  "A gain is room the released decoder clamped: a policy that pushed against that clamp in training "
                  "now moves further.", "",
                  md_table(["servo", "joint", "released lo", "released hi", "new lo", "new hi", "window", "loss lo",
                            "loss hi", "gain lo", "gain hi", "range", "note"],
                           [[r["servo"], r["name"], f1(r["released_lo"]), f1(r["released_hi"]), f1(r["new_lo"]),
                             f1(r["new_hi"]), f"{r['window_lo']:+.0f}..{r['window_hi']:+.0f}", f"{r['loss_lo']:.1f}",
                             f"{r['loss_hi']:.1f}", f"{r['gain_lo']:.1f}", f"{r['gain_hi']:.1f}", r["verdict"], r["note"]]
                            for r in rows]), ""]
        worst = "FAIL" if any(r["verdict"] == "FAIL" for r in rows) else \
            "WARN" if any(r["verdict"] == "WARN" for r in rows) else "PASS"
        verdicts[f"{k}: trained range kept at this stand (loss <= {lim_txt} deg per joint)"] = worst
        wider = [r["name"] for r in rows if max(r["gain_lo"], r["gain_hi"]) > TOL_DEG]
        if wider:
            verdicts[f"{k}: no joint wider than trained (informational)"] = "NOTE: " + ", ".join(wider)

    fails = [r for k in all_rows for r in all_rows[k] if r["verdict"] == "FAIL"]
    lines += ["## Joints to remount", ""]
    if fails:
        seen = set()
        for r in fails:
            if r["servo"] in seen:
                continue
            seen.add(r["servo"])
            lines.append(f"- servo {r['servo']} ({r['name']}): {r['note']}. The fix: remount that joint's horn "
                         "(`mp4link centre --ids N`, refit the horn nearer the stand's angle), recalibrate (`calib`, "
                         "`calib --zero N`), then run calibrate_robot.sh again.")
    else:
        lines.append("- none: every joint keeps the released range within the threshold")
    lines.append("")

    overall = "FAIL" if any(v == "FAIL" for v in verdicts.values()) else \
        "WARN" if any(v == "WARN" for v in verdicts.values()) else "PASS"
    summary = ["## Verdicts", "", md_table(["check", "result"], [[k, v] for k, v in verdicts.items()]), "",
               f"**Overall: {overall}**", ""]
    text = "\n".join(lines[:6] + summary + lines[6:])
    Path(a.out_md).write_text(text)
    Path(a.out_json).write_text(json.dumps({"name": a.name, "overall": overall, "verdicts": verdicts,
                                            "bounds": all_rows, "contract_sha256": sha(a.contract)},
                                           indent=1, default=float) + "\n")
    print(f"overall {overall}")
    for k, v in verdicts.items():
        if v != "PASS":
            print(f"  {v}: {k}")
    for k, rows in all_rows.items():
        for r in rows:
            if r["verdict"] != "PASS":
                print(f"  {k} servo {r['servo']} ({r['name']}): {r['verdict']}: {r['note']}")
    return 0 if overall != "FAIL" else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("released")
    s = sub.add_parser("inspect")
    s.add_argument("offsets")
    s.add_argument("--base", required=True)
    s = sub.add_parser("contract")
    s.add_argument("offsets")
    s.add_argument("--base", required=True)
    s.add_argument("--note", required=True)
    s.add_argument("--out", required=True)
    s = sub.add_parser("report")
    for k in ("name", "offsets", "contract", "released-walker", "released-getup", "walker", "getup", "check-walker",
              "check-getup", "out-md", "out-json"):
        s.add_argument("--" + k, required=True)
    s.add_argument("--released-walker-label", default="")
    s.add_argument("--released-getup-label", default="")
    s.add_argument("--max-loss-deg", type=float, default=5.0)
    s.add_argument("--max-loss-getup-deg", type=float, default=40.0)
    s.add_argument("--max-loss-getup-fl-hip-deg", type=float, default=20.0)
    a = ap.parse_args(argv)
    return {"released": cmd_released, "inspect": cmd_inspect, "contract": cmd_contract,
            "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
