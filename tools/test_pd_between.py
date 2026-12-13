#!/usr/bin/env python3
"""Regressions for pd_between.py, run under ctest.

pd_between.py's rule, case by case (decide), and its reading of a flag's
text (flag_stretches). No log is read here."""
import copy
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import pd_between  # noqa: E402

CONSOLE = ("  PD engaged at t=3.2839 s (the sample after the release marker)\n"
           + pd_between.RUN_OVER + "\n")
BASE = {
    "run_mode": "arm-pd", "motion": "track", "checker_exit": 0,
    "osc_exit": 0, "flags": [], "no_flag_line": True, "phases_exit": 0,
    "track_exit": 0, "track_outcome": "COMPLETED",
    "track_summary": {"state": "5", "bad_sample": "0"},
    "bus": {"read_failures": "0", "write_failures": "0", "stop": "none",
            "end": "observer_veto", "released": "1", "marker_timeout": "0",
            "operator_end": "1", "window_complete": "0"},
    "engage_t": "3.283890", "motion_stopped": "0", "console": CONSOLE,
    "bounds": {j: {k: "0" for k in pd_between.BOUND_KEYS} for j in range(7)},
    "timing": {"rate_hz": 999.9, "max_interval_s": 0.00115, "over_1_5": 0.0,
               "over_5": 0.0, "reply_mean_s": 4.4e-6, "reply_max_s": 30e-6,
               "write_to_read_max_s": 30e-6},
    "emulator": False, "rest_errors": {}}
AFTER = "tilt (joint 1): after: +3.10 deg in the second from t=36.00 s"
DWELL = "tilt (joint 1): dwell: +3.40 deg in the second from t=20.00 s"
DWELL_AFTER = DWELL + ", after: +3.10 deg in the second from t=26.00 s"
AFTER2 = AFTER + "; elbow (joint 3): after: -2.40 deg in the second from t=36.20 s"
WAIT = "tilt (joint 1): waiting: +2.10 deg in the second from t=5.00 s"
BOTH = "tilt (joint 1): waiting: +2.10 deg in the second from t=5.00 s, after: +3.10 deg in the second from t=36.00 s"


def case(name, expect_allowed, **changes):
    r = copy.deepcopy(BASE)
    for key, value in changes.items():
        if key in ("bus", "track_summary", "timing"):
            r[key].update(value)
        elif key == "bounds":
            for j, v in value.items():
                if v is None:
                    del r[key][j]
                else:
                    r[key][j].update(v)
        else:
            r[key] = value
    why = pd_between.decide(r)
    ok = (not why) == expect_allowed
    print(("ok   " if ok else "FAIL ") + name + ": "
          + ("allowed" if not why else "pause (" + "; ".join(why) + ")"))
    return ok


def flagged(*flags, exact=None, drop=()):
    """A run with these flags. The structured figures (rest_errors) are
    those the off-reference texts show, unless exact gives one:
    {(who, span): the unrounded figure}; drop: (who, span) left out."""
    rest = {}
    for name, what in flags:
        if name == "off-reference":
            for who, span, shown in pd_between.flag_stretches(what) or []:
                rest[(who, span)] = shown
    rest.update(exact or {})
    for key in drop:
        rest.pop(key, None)
    return {"osc_exit": 1, "flags": list(flags), "no_flag_line": False,
            "rest_errors": rest}


T_AFTER, T_DWELL = ("tilt (joint 1)", "after"), ("tilt (joint 1)", "dwell")


def rate_case(name, expect_allowed, cycles, span):
    """The rate as timing_of reads it from the log's summary."""
    t, _ = pd_between.timing_of({
        "cycles": str(cycles), "first_feedback_time_s": "600000.000000",
        "last_feedback_time_s": f"{600000 + span:.6f}",
        "max_feedback_interval_s": "0.00115",
        "intervals_over_1_5_periods": "0", "intervals_over_5_periods": "0",
        "mean_reply_to_write_s": "0.0000044",
        "max_reply_to_write_s": "0.00003", "max_write_to_read_s": "0.00003"})
    return case(f"{name} ({t['rate_hz']:.3f} Hz)", expect_allowed,
                timing=t)


HOLD = {"motion": "hold", "track_outcome": "not a track",
        "track_summary": {"state": None, "bad_sample": None}}
results = [
    case("a completed track, no flag", True),
    case("a hold, no flag", True, **HOLD),
    case("track: off-reference after, one joint", True,
         **flagged(("off-reference", AFTER))),
    case("track: the tilt off-reference in the dwell", True,
         **flagged(("off-reference", DWELL))),
    case("track: the tilt off-reference in the dwell and after", True,
         **flagged(("off-reference", DWELL_AFTER))),
    case("track: the tilt 5.00 degrees off after", True,
         **flagged(("off-reference", AFTER.replace("+3.10", "-5.00")))),
    case("track: the tilt 5.01 degrees off after", False,
         **flagged(("off-reference", AFTER.replace("+3.10", "-5.01")))),
    # the unrounded figure decides, not the text's two decimals
    case("track: the tilt exactly +5 degrees off after", True,
         **flagged(("off-reference", AFTER.replace("+3.10", "+5.00")),
                   exact={T_AFTER: 5.0})),
    case("track: the tilt +5.004 off after, shown as +5.00", False,
         **flagged(("off-reference", AFTER.replace("+3.10", "+5.00")),
                   exact={T_AFTER: 5.004})),
    case("track: the tilt exactly -5 degrees off after", True,
         **flagged(("off-reference", AFTER.replace("+3.10", "-5.00")),
                   exact={T_AFTER: -5.0})),
    case("track: the tilt -5.004 off after, shown as -5.00", False,
         **flagged(("off-reference", AFTER.replace("+3.10", "-5.00")),
                   exact={T_AFTER: -5.004})),
    case("track: the tilt exactly +5 degrees off in the dwell", True,
         **flagged(("off-reference", DWELL.replace("+3.40", "+5.00")),
                   exact={T_DWELL: 5.0})),
    case("track: the tilt +5.004 off in the dwell, shown as +5.00", False,
         **flagged(("off-reference", DWELL.replace("+3.40", "+5.00")),
                   exact={T_DWELL: 5.004})),
    case("track: the tilt exactly -5 degrees off in the dwell", True,
         **flagged(("off-reference", DWELL.replace("+3.40", "-5.00")),
                   exact={T_DWELL: -5.0})),
    case("track: the tilt -5.004 off in the dwell, shown as -5.00", False,
         **flagged(("off-reference", DWELL.replace("+3.40", "-5.00")),
                   exact={T_DWELL: -5.004})),
    case("track: the dwell within, after +5.004 shown as +5.00", False,
         **flagged(("off-reference", DWELL_AFTER.replace("+3.10", "+5.00")),
                   exact={T_AFTER: 5.004})),
    case("track: the tilt's flag without a structured figure", False,
         **flagged(("off-reference", AFTER), drop=(T_AFTER,))),
    case("track: a structured figure that is not the text's", False,
         **flagged(("off-reference", AFTER), exact={T_AFTER: 3.2})),
    rate_case("timing: 19941 cycles over 20.00060 s", False, 19941,
              20.0006),
    rate_case("timing: 19941 cycles over 20.00000 s", True, 19941, 20.0),
    rate_case("timing: 19942 cycles over 20.00060 s", True, 19942,
              20.0006),
    case("timing: one cycle (no rate)", False,
         timing=pd_between.timing_of({"cycles": "1",
                                      "first_feedback_time_s": "1.0",
                                      "last_feedback_time_s": "1.0"})[0]),
    case("track: the tilt within the range after, beyond it in the dwell",
         False, **flagged(("off-reference",
                           DWELL_AFTER.replace("+3.40", "+6.20")))),
    case("track: the elbow alone off-reference after", False,
         **flagged(("off-reference", "elbow (joint 3): after: -2.40 deg in the second from t=36.20 s"))),
    case("track: off-reference after, the tilt and the elbow", False,
         **flagged(("off-reference", AFTER2))),
    case("track: the tilt swinging in the dwell, quiet after", False,
         **flagged(("swinging-at-rest", "tilt (joint 1): dwell: 10 reversals in the second from t=21.00 s"))),
    case("track: one update at the pan's feedback cap, no flag", False,
         bounds={0: {"clamped_updates": "1"}}),
    case("track: one update at the wrist's feedforward bound", False,
         bounds={6: {"ff_clamped_updates": "1"}}),
    case("track: one update at the tilt's effort limit", False,
         bounds={1: {"effort_clamped_updates": "1"}}),
    case("hold: one update at the elbow's feedback cap", False, **HOLD,
         bounds={3: {"clamped_updates": "1"}}),
    case("a joint's summary line missing", False, bounds={4: None}),
    case("a bound count missing", False,
         bounds={2: {"clamped_updates": None}}),
    case("timing: 997.0 Hz", True, timing={"rate_hz": 997.0}),
    case("timing: 996.9 Hz", False, timing={"rate_hz": 996.9}),
    case("timing: 948.9 Hz on the arm", False, timing={"rate_hz": 948.9}),
    case("timing: 948.9 Hz with --emulator", True, emulator=True,
         timing={"rate_hz": 948.9}),
    case("timing: three intervals over 1.5 periods", True,
         timing={"over_1_5": 3.0}),
    case("timing: four intervals over 1.5 periods", False,
         timing={"over_1_5": 4.0}),
    case("timing: one interval over 5 periods", False,
         timing={"over_5": 1.0}),
    case("timing: one interval over 5 periods with --emulator", True,
         emulator=True, timing={"over_5": 1.0}),
    case("timing: largest reply to write 215 us with --emulator", True,
         emulator=True, timing={"reply_max_s": 215e-6}),
    case("timing: mean reply to write 20 us", True,
         timing={"reply_mean_s": 20e-6}),
    case("timing: mean reply to write 21 us", False,
         timing={"reply_mean_s": 21e-6}),
    case("timing: largest reply to write 200 us", True,
         timing={"reply_max_s": 200e-6}),
    case("timing: largest reply to write 201 us", False,
         timing={"reply_max_s": 201e-6}),
    case("timing: the rate missing", False, timing={"rate_hz": None}),
    case("timing: the rate missing with --emulator", False, emulator=True,
         timing={"rate_hz": None}),
    case("timing: the largest reply to write missing", False,
         timing={"reply_max_s": None}),
    case("hold: the tilt off-reference named 'dwell'", False, **HOLD,
         **flagged(("off-reference", DWELL))),
    case("track: off-reference while waiting", False,
         **flagged(("off-reference", WAIT))),
    case("track: off-reference waiting and after on one joint", False,
         **flagged(("off-reference", BOTH))),
    case("track: off-reference after on one joint, waiting on another", False,
         **flagged(("off-reference", AFTER + "; " + WAIT.replace("tilt (joint 1)", "pan (joint 0)")))),
    case("hold: off-reference", False, **HOLD,
         **flagged(("off-reference", "tilt (joint 1): hold: +2.50 deg in the second from t=9.00 s"))),
    case("hold: off-reference named 'after'", False, **HOLD,
         **flagged(("off-reference", AFTER))),
    case("track: a second flag beside the allowed one", False,
         **flagged(("off-reference", AFTER), ("rings", "pan (joint 0): moving: 14 reversals in the second from t=20.00 s"))),
    case("track: at-the-cap", False,
         **flagged(("at-the-cap", "pan (joint 0): moving: 949 rows in the second from t=9.03 s"))),
    case("track: near-the-stop", False,
         **flagged(("near-the-stop", "joint 5 at 1.70 rad/s"))),
    case("track: off-reference with a text of another form", False,
         **flagged(("off-reference", "after: +3.10 deg"))),
    case("pd_osc.py exit 1 without a flag line", False, osc_exit=1, no_flag_line=False),
    case("pd_osc.py exit 0 without its no-flag line", False, no_flag_line=False),
    case("pd_osc.py exit 2", False, osc_exit=2),
    case("pd_osc.py exit 3", False, osc_exit=3),
    case("checker exit 1", False, checker_exit=1),
    case("checker exit 3 (the replay skipped)", False, checker_exit=3),
    case("pd_phases.py exit 1", False, phases_exit=1),
    case("pd_track.py exit 1", False, track_exit=1),
    case("outcome TRACK STALLED", False, track_outcome="TRACK STALLED",
         track_summary={"state": "7"}),
    case("outcome NOT ARRIVED", False, track_outcome="NOT ARRIVED",
         track_summary={"state": "6"}),
    case("bad_sample=1 with everything else as a completed track", False,
         track_summary={"bad_sample": "1"}),
    case("state 5 missing", False, track_summary={"state": None}),
    case("bad_sample missing", False, track_summary={"bad_sample": None}),
    case("state 7 with the outcome still COMPLETED", False,
         track_summary={"state": "7"}),
    case("read_failures 1", False, bus={"read_failures": "1"}),
    case("write_failures 1", False, bus={"write_failures": "1"}),
    case("the arm's stop", False, bus={"stop": "feedback_gap"}),
    case("another end", False, bus={"end": "read_failure"}),
    case("no release", False, bus={"released": "0"}),
    case("marker timeout", False, bus={"marker_timeout": "1"}),
    case("ended at the window's end", True,
         bus={"operator_end": "0", "window_complete": "1"}),
    case("ended neither way", False,
         bus={"operator_end": "0", "window_complete": "0"}),
    case("motion stop", False, motion_stopped="1"),
    case("motion stop line missing", False, motion_stopped="missing"),
    case("no console text", False, console=None),
    case("console without RUN OVER", False,
         console="  PD engaged at t=3.2839 s\n"),
    case("console with SHUTDOWN FAULT", False,
         console=CONSOLE + "SHUTDOWN FAULT\n"),
    case("another run's console", False,
         console=CONSOLE.replace("3.2839", "3.3031")),
    case("two consoles pasted", False, console=CONSOLE + CONSOLE),
    case("a single joint's log", False, run_mode="joint-pd"),
    case("neither hold nor track", False, motion="step"),
]
assert pd_between.flag_stretches(AFTER2) == [
    ("tilt (joint 1)", "after", 3.1), ("elbow (joint 3)", "after", -2.4)]
assert pd_between.flag_stretches(BOTH) == [
    ("tilt (joint 1)", "waiting", 2.1), ("tilt (joint 1)", "after", 3.1)]
assert pd_between.flag_stretches(DWELL_AFTER) == [
    ("tilt (joint 1)", "dwell", 3.4), ("tilt (joint 1)", "after", 3.1)]
assert pd_between.flag_stretches("after: +3.10 deg") is None
print(f"{sum(results)} of {len(results)} cases as expected")
if not all(results):
    sys.exit(1)
print("pd between regressions OK")
