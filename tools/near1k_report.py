"""Figures and numbers of the near-1 kHz study's report.

Reads logs of the 1 kHz joint PD (x7_pd --joint all --track) and of the
100 Hz follower (x7_follow, position mode and current-based position
mode) on the same taught motion, and writes PNG figures and summary.json
into --out. Reads only; the logs are never copied.

    uv run --project tools tools/near1k_report.py --out OUT \
        --pd B4.csv --position POS/hardware.csv --cbp CBP/hardware.csv \
        [--pd-repeat RUN.csv ...] [--timing RUN.csv] \
        [--pushed PUSHED.csv --unpushed RUN.csv]

    uv run --project tools tools/near1k_report.py --check-fk DIAGNOSTICS.csv

--check-fk compares this file's forward kinematics with the library's
(the fk_pos columns of an x7_plan_ptp --diagnostics table).

Every tracking figure is over the taught motion's own 14.04 s: for a PD
log the rows of track state 4 between the reference's 0.20 s of rest
frames, for a follower log the rows of the tracking phase. The error of a
joint is its measured angle minus the run's own reference at the same
instant; the hand error is the distance between the hand positions that
the model gives for the measured and for the reference joint angles.
"""
from __future__ import annotations

import argparse
import csv
import json
import pathlib
import re
import sys

import numpy as np

MOTION_S = 14.04
REST_S = 0.20
JOINTS = ("Shoulder pan", "Shoulder tilt", "Upper-arm twist", "Elbow",
          "Forearm twist", "Wrist flex", "Wrist rotation")
MODEL = pathlib.Path(__file__).resolve().parent.parent / "models" / \
    "crane_x7" / "crane_x7.ztk"
HAND_LINK = "crane_x7_tcp_link"

# Colours: one fixed colour per controller in every figure.
INK, MUTED, GRID = "#191919", "#666666", "#e3e3e3"
COLOR = {"position": "#f47230", "cbp": "#00b894", "pd": "#257de0"}
LABEL = {"position": "100 Hz position mode",
         "cbp": "100 Hz current-based position mode",
         "pd": "1 kHz joint PD (current mode)"}
ORDER = ("position", "cbp", "pd")


# ---------------------------------------------------------------- model

def load_links(path=MODEL):
    """The [roki::link] sections: name -> (parent, revolute, pos, att)."""
    links, cur = {}, None
    lines = pathlib.Path(path).read_text().splitlines()
    i = 0
    while i < len(lines):
        line = lines[i].strip()
        if line.startswith("["):
            cur = {"pos": np.zeros(3), "att": np.eye(3), "parent": None,
                   "revolute": False} if line == "[roki::link]" else None
        elif cur is not None:
            key, _, value = line.partition(":")
            value = value.strip()
            if key == "name":
                links[value] = cur
            elif key == "jointtype":
                cur["revolute"] = value == "revolute"
            elif key == "parent":
                cur["parent"] = value
            elif key == "pos":
                cur["pos"] = np.array(
                    [float(x) for x in value.strip("() ").split(",")])
            elif key == "att":
                rows = [[float(x) for x in lines[i + k].split(",")]
                        for k in (1, 2, 3)]
                cur["att"] = np.array(rows)
                i += 3
        i += 1
    return links


def hand_chain(links, hand=HAND_LINK):
    """The links from the base to the hand, and the arm joints' links."""
    chain, name = [], hand
    while name is not None and name in links:
        chain.append(links[name])
        name = links[name]["parent"]
    chain.reverse()
    if sum(1 for link in chain if link["revolute"]) != 7:
        raise ValueError("the hand's chain does not have seven joints")
    return chain


def hand_positions(q, chain=None):
    """q: (n, 7) arm joint angles [rad] -> (n, 3) hand positions [m].

    A revolute link turns about the z axis of its own frame (roki)."""
    chain = chain or hand_chain(load_links())
    q = np.atleast_2d(np.asarray(q, dtype=float))
    n = q.shape[0]
    rot = np.tile(np.eye(3), (n, 1, 1))
    pos = np.zeros((n, 3))
    j = 0
    for link in chain:
        pos = pos + rot @ link["pos"]
        rot = rot @ link["att"]
        if link["revolute"]:
            c, s = np.cos(q[:, j]), np.sin(q[:, j])
            rz = np.zeros((n, 3, 3))
            rz[:, 0, 0], rz[:, 0, 1] = c, -s
            rz[:, 1, 0], rz[:, 1, 1] = s, c
            rz[:, 2, 2] = 1.0
            rot = rot @ rz
            j += 1
    return pos


def check_fk(path):
    with open(path) as f:
        rows = list(csv.DictReader(line for line in f
                                   if not line.startswith("#")))
    q = np.array([[float(r[f"q{j}_rad"]) for j in range(7)] for r in rows])
    want = np.array([[float(r[f"fk_pos_{a}_m"]) for a in "xyz"]
                     for r in rows])
    worst = float(np.abs(hand_positions(q) - want).max())
    print(f"{len(rows)} postures, largest difference {worst * 1e6:.3f} um")
    return 0 if worst < 1e-6 else 1


# ----------------------------------------------------------------- logs

def read_columns(path, names, keep=None):
    """Columns `names` of a commented CSV as float arrays; keep(row, ix)
    selects rows. Returns (columns, header comment lines)."""
    out = {n: [] for n in names}
    comments, ix = [], None
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("#"):
                comments.append(line.rstrip("\n"))
                continue
            v = line.rstrip("\n").split(",")
            if ix is None:
                ix = {n: i for i, n in enumerate(v)}
                continue
            if keep is not None and not keep(v, ix):
                continue
            for n in names:
                out[n].append(float(v[ix[n]]))
    return {n: np.array(a) for n, a in out.items()}, comments


def load_pd(path):
    """A PD log's tracking rows over the motion: t, q, q_ref and torques."""
    names = (["t", "feedback_time"] + [f"q{j}" for j in range(7)]
             + [f"tau_request{j}" for j in range(7)]
             + [f"pd_{k}{j}" for j in range(7)
                for k in ("q_ref", "tau", "ff_model", "tau_ff",
                          "tau_applied", "v", "dq_ref")])
    cols, _ = read_columns(
        path, names,
        lambda v, ix: v[ix["pd_track_state"]].strip() in ("4", "4.0"))
    t = cols["t"] - cols["t"][0] - REST_S
    sel = (t >= -1e-9) & (t <= MOTION_S + 1e-9)

    def stack(prefix):
        return np.column_stack([cols[f"{prefix}{j}"][sel] for j in range(7)])

    return {"t": t[sel], "t_fb": cols["feedback_time"][sel],
            "q": stack("q"), "q_ref": stack("pd_q_ref"),
            "tau_fb": stack("pd_tau"), "ff_model": stack("pd_ff_model"),
            "tau_ff": stack("pd_tau_ff"), "tau_pd": stack("pd_tau_applied"),
            "tau": stack("tau_request"),
            "v": stack("pd_v"), "dq_ref": stack("pd_dq_ref")}


def load_follow(path):
    """A follower log's tracking phase over the motion."""
    with open(path) as f:
        rows = [r for r in csv.DictReader(line for line in f
                                          if not line.startswith("#"))
                if r["phase"] == "tracking"]
    t = np.array([float(r["time_s"]) for r in rows])
    t = t - t[0]
    sel = t <= MOTION_S + 1e-9
    q = np.array([[float(r[f"q{j}_rad"]) for j in range(7)] for r in rows])
    ref = np.array([[float(r[f"qref{j}_rad"]) for j in range(7)]
                    for r in rows])
    return {"t": t[sel], "q": q[sel], "q_ref": ref[sel]}


def load_intervals(path):
    """Every cycle's feedback interval [ms] and its run time [s]."""
    cols, comments = read_columns(path, ["t", "feedback_time"])
    dt = np.diff(cols["feedback_time"]) * 1e3
    return cols["t"][1:], dt, comments


def motion_facts(run):
    """The reference motion itself: each joint's range and peak speed,
    and the length of the hand's reference path."""
    hand = hand_positions(run["q_ref"])
    return {"joint_range_deg": np.degrees(
                np.ptp(run["q_ref"], axis=0)).tolist(),
            "peak_ref_speed_rad_s": np.abs(
                run["dq_ref"]).max(axis=0).tolist(),
            "hand_path_m": float(np.linalg.norm(
                np.diff(hand, axis=0), axis=1).sum())}


def stats(run):
    err = np.degrees(run["q"] - run["q_ref"])
    hand = 1e3 * np.linalg.norm(
        hand_positions(run["q"]) - hand_positions(run["q_ref"]), axis=1)
    return {
        "joint_max_deg": [float(np.abs(err[:, j]).max()) for j in range(7)],
        "joint_rms_deg": [float(np.sqrt((err[:, j] ** 2).mean()))
                          for j in range(7)],
        "hand_max_mm": float(hand.max()),
        "hand_rms_mm": float(np.sqrt((hand ** 2).mean())),
        "rows": int(len(run["t"])),
    }


# -------------------------------------------------------------- figures

def style(plt):
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 9,
        "text.color": INK, "axes.labelcolor": INK,
        "axes.edgecolor": MUTED, "axes.linewidth": 0.6,
        "xtick.color": MUTED, "ytick.color": MUTED,
        "xtick.labelcolor": INK, "ytick.labelcolor": INK,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.titlesize": 9.5, "axes.titleweight": "bold",
        "axes.titlelocation": "left", "legend.frameon": False,
        "figure.dpi": 100, "savefig.dpi": 180,
        "savefig.facecolor": "white", "figure.facecolor": "white",
    })


def top_legend(fig, handles, ncol):
    fig.legend(handles=handles, loc="upper left", ncol=ncol,
               bbox_to_anchor=(0.01, 1.0), handlelength=1.6,
               columnspacing=1.6)


def fig_joint_errors(plt, runs, out):
    fig, axes = plt.subplots(4, 2, figsize=(9.2, 8.4), sharex=True)
    axes = axes.ravel()
    handles = []
    for j in range(7):
        ax = axes[j]
        for key in ORDER:
            r = runs[key]
            (h,) = ax.plot(r["t"], np.degrees(r["q"][:, j] - r["q_ref"][:, j]),
                           color=COLOR[key], lw=1.2, label=LABEL[key])
            if j == 0:
                handles.append(h)
        ax.axhline(0, color=MUTED, lw=0.6)
        ax.set_title(JOINTS[j])
        ax.set_ylabel("error [deg]")
    axes[7].axis("off")
    for ax in (axes[5], axes[6]):
        ax.set_xlabel("time into the motion [s]")
    axes[5].tick_params(labelbottom=True)
    top_legend(fig, handles, 3)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out / "joint_errors.png")
    plt.close(fig)


def fig_joint_angles(plt, runs, out, joints=(1, 3)):
    fig, axes = plt.subplots(len(joints), 1, figsize=(9.2, 5.6), sharex=True)
    handles = []
    for ax, j in zip(axes, joints):
        (h0,) = ax.plot(runs["pd"]["t"], np.degrees(runs["pd"]["q_ref"][:, j]),
                        color=MUTED, lw=1.0, ls="--", label="reference")
        hs = [h0]
        for key in ORDER:
            r = runs[key]
            (h,) = ax.plot(r["t"], np.degrees(r["q"][:, j]),
                           color=COLOR[key], lw=1.3, label=LABEL[key])
            hs.append(h)
        handles = hs
        ax.set_title(JOINTS[j])
        ax.set_ylabel("angle [deg]")
    axes[-1].set_xlabel("time into the motion [s]")
    top_legend(fig, handles, 4)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out / "joint_angles.png")
    plt.close(fig)


def fig_joint_bars(plt, summary, out):
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 5.8), sharex=True)
    x = np.arange(7)
    width = 0.26
    for ax, field, title in (
            (axes[0], "joint_rms_deg", "RMS error over the motion"),
            (axes[1], "joint_max_deg", "Largest error over the motion")):
        for k, key in enumerate(ORDER):
            vals = summary[key][field]
            bars = ax.bar(x + (k - 1) * width, vals, width * 0.92,
                          color=COLOR[key], label=LABEL[key])
            for b, v in zip(bars, vals):
                ax.annotate(f"{v:.2f}", (b.get_x() + b.get_width() / 2, v),
                            ha="center", va="bottom", fontsize=6.5,
                            xytext=(0, 1), textcoords="offset points")
        ax.set_title(title)
        ax.set_ylabel("[deg]")
        ax.grid(axis="x", visible=False)
    axes[1].set_xticks(x, JOINTS, fontsize=8)
    handles, _ = axes[0].get_legend_handles_labels()
    top_legend(fig, handles, 3)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out / "joint_bars.png")
    plt.close(fig)


def fig_hand(plt, runs, summary, out):
    hand = {k: hand_positions(runs[k]["q"]) for k in ORDER}
    ref = hand_positions(runs["pd"]["q_ref"])
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.6))
    handles = []
    for ax, (a, b), title in ((axes[0], (0, 1), "Top view"),
                              (axes[1], (0, 2), "Side view")):
        (h0,) = ax.plot(1e3 * ref[:, a], 1e3 * ref[:, b], color=MUTED,
                        lw=1.0, ls="--", label="reference")
        hs = [h0]
        for key in ORDER:
            (h,) = ax.plot(1e3 * hand[key][:, a], 1e3 * hand[key][:, b],
                           color=COLOR[key], lw=1.2, label=LABEL[key])
            hs.append(h)
        handles = hs
        ax.plot(1e3 * ref[0, a], 1e3 * ref[0, b], "o", color=INK, ms=4)
        ax.annotate("start", (1e3 * ref[0, a], 1e3 * ref[0, b]),
                    xytext=(5, 5), textcoords="offset points", fontsize=8)
        ax.set_title(title)
        ax.set_xlabel("xyz"[a] + " [mm]")
        ax.set_ylabel("xyz"[b] + " [mm]")
        ax.set_aspect("equal", adjustable="datalim")
    top_legend(fig, handles, 4)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(out / "hand_path.png")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9.2, 4.2))
    for key in ORDER:
        r = runs[key]
        e = 1e3 * np.linalg.norm(
            hand[key] - hand_positions(r["q_ref"]), axis=1)
        s = summary[key]
        ax.plot(r["t"], e, color=COLOR[key], lw=1.3,
                label=f"{LABEL[key]}: rms {s['hand_rms_mm']:.1f} mm, "
                      f"largest {s['hand_max_mm']:.1f} mm")
    ax.set_title("Distance of the hand from its reference position")
    ax.set_xlabel("time into the motion [s]")
    ax.set_ylabel("hand error [mm]")
    ax.set_ylim(bottom=0)
    handles, _ = ax.get_legend_handles_labels()
    top_legend(fig, handles, 1)
    fig.tight_layout(rect=(0, 0, 1, 0.84))
    fig.savefig(out / "hand_error.png")
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(9.2, 6.0), sharex=True)
    for ax, a in zip(axes, range(3)):
        for key in ORDER:
            r = runs[key]
            e = 1e3 * (hand[key][:, a] - hand_positions(r["q_ref"])[:, a])
            ax.plot(r["t"], e, color=COLOR[key], lw=1.2, label=LABEL[key])
        ax.axhline(0, color=MUTED, lw=0.6)
        ax.set_title("Hand error along " + "xyz"[a]
                     + (" (forward)", " (left)", " (up)")[a])
        ax.set_ylabel("[mm]")
    axes[-1].set_xlabel("time into the motion [s]")
    handles, _ = axes[0].get_legend_handles_labels()
    top_legend(fig, handles, 3)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out / "hand_error_xyz.png")
    plt.close(fig)


def fig_timing(plt, path, out):
    t, dt, _ = load_intervals(path)
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 3.4))
    ax = axes[0]
    ax.hist(dt, bins=np.arange(0.80, 1.2501, 0.005), color=COLOR["pd"])
    ax.set_yscale("log")
    ax.set_title("Cycle interval, distribution")
    ax.set_xlabel("interval between feedback samples [ms]")
    ax.set_ylabel("cycles (log scale)")
    ax = axes[1]
    ax.plot(t, dt, ".", color=COLOR["pd"], ms=1.5)
    ax.set_title("Cycle interval over the run")
    ax.set_xlabel("run time [s]")
    ax.set_ylabel("interval [ms]")
    ax.set_ylim(0, max(2.2, float(dt.max()) * 1.08))
    fig.tight_layout()
    fig.savefig(out / "loop_timing.png")
    plt.close(fig)
    return {"cycles": int(len(dt) + 1),
            "rate_hz": float(1e3 / dt.mean()),
            "mean_ms": float(dt.mean()), "max_ms": float(dt.max()),
            "p50_ms": float(np.percentile(dt, 50)),
            "p99_ms": float(np.percentile(dt, 99.0)),
            "p999_ms": float(np.percentile(dt, 99.9)),
            "over_1_5_ms": int((dt > 1.5).sum())}


def fig_torque(plt, run, out, joints=(1, 3)):
    fig, axes = plt.subplots(len(joints), 1, figsize=(9.2, 5.8), sharex=True)
    parts = (("tau", INK, "total joint torque"),
             ("gravity", "#6a4ce2", "gravity term"),
             ("tau_ff", COLOR["cbp"], "feedforward"),
             ("tau_fb", COLOR["pd"], "PD feedback"))
    data = dict(run)
    data["gravity"] = run["tau"] - run["tau_pd"]
    for ax, j in zip(axes, joints):
        for key, color, label in parts:
            ax.plot(run["t"], data[key][:, j], color=color,
                    lw=1.4 if key == "tau" else 1.0, label=label)
        ax.axhline(0, color=MUTED, lw=0.6)
        ax.set_title(JOINTS[j])
        ax.set_ylabel("torque [Nm]")
    axes[-1].set_xlabel("time into the motion [s]")
    handles, _ = axes[0].get_legend_handles_labels()
    top_legend(fig, handles, 4)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out / "torque_parts.png")
    plt.close(fig)
    return {JOINTS[j]: {k: float(np.sqrt((data[k][:, j] ** 2).mean()))
                        for k, _, _ in parts} for j in range(7)}


def velocity_estimates(t, q, width, tau=0.003, res_tau=0.030):
    """JointPd's velocity estimate replayed on a logged position column
    with the feedback samples' own time stamps (the controller's clock):
    the plain low-passed difference (width 0) or the one with a hysteresis
    band of +-width [rad] and the slow residual path."""
    v = np.zeros(len(q))
    held, v_fast, v_res, res_prev = q[0], 0.0, 0.0, 0.0
    for k in range(1, len(q)):
        dt = t[k] - t[k - 1]
        new = min(max(held, q[k] - width), q[k] + width)
        v_fast += dt / (tau + dt) * ((new - held) / dt - v_fast)
        held = new
        res = q[k] - held
        if width > 0.0:
            v_res += dt / (res_tau + dt) * ((res - res_prev) / dt - v_res)
        res_prev = res
        v[k] = v_fast + v_res
    return v


def fig_velocity(plt, run, out, joint=0, span_s=0.6,
                 width=0.0015493206, kd=0.375):
    """The slowest stretch of the joint's reference: its encoder reading
    and the two velocity estimates, in the torque the damping makes of
    them."""
    t, q = run["t"], run["q"][:, joint]
    n = int(span_s * 1000)
    speed = np.abs(run["dq_ref"][:, joint])
    peak = np.array([speed[i:i + n].max()
                     for i in range(1000, len(t) - n, 50)])
    i0 = 1000 + 50 * int(peak.argmin())
    sl = slice(i0, i0 + n)
    plain = velocity_estimates(run["t_fb"], q, 0.0)
    hyst = velocity_estimates(run["t_fb"], q, width)
    count = 2 * np.pi / 4096
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 5.0), sharex=True)
    axes[0].plot(t[sl], (q[sl] - q[i0]) / count, color=INK, lw=1.0,
                 drawstyle="steps-post")
    axes[0].set_title(f"{JOINTS[joint]}: encoder reading while the "
                      "reference is almost at rest")
    axes[0].set_ylabel("position [encoder counts]")
    axes[1].plot(t[sl], kd * plain[sl], color=MUTED, lw=1.0,
                 label="3 ms low-pass of the difference alone")
    axes[1].plot(t[sl], kd * hyst[sl], color=COLOR["pd"], lw=1.4,
                 label="with the hysteresis band and the residual path "
                       "(as run)")
    axes[1].axhline(0, color=MUTED, lw=0.6)
    axes[1].set_title("Damping torque that the velocity estimate produces "
                      f"(Kd = {kd:g} Nm s/rad)")
    axes[1].set_ylabel("Kd * v [Nm]")
    axes[1].set_xlabel("time into the motion [s]")
    handles, _ = axes[1].get_legend_handles_labels()
    top_legend(fig, handles, 2)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out / "velocity_estimate.png")
    plt.close(fig)
    settle = slice(200, None)
    return {"joint": JOINTS[joint], "window_start_s": float(t[i0]),
            "replay_vs_log_max_rad_s": float(
                np.abs(hyst[settle] - run["v"][settle, joint]).max()),
            "plain_rms_rad_s": float(np.sqrt((plain[sl] ** 2).mean())),
            "hyst_rms_rad_s": float(np.sqrt((hyst[sl] ** 2).mean())),
            "plain_peak_rad_s": float(np.abs(plain[sl]).max()),
            "hyst_peak_rad_s": float(np.abs(hyst[sl]).max())}


def fig_repeats(plt, runs, out):
    """rms error per joint of repeated PD runs with the same settings."""
    fig, ax = plt.subplots(figsize=(9.2, 3.2))
    x = np.arange(7)
    n = len(runs)
    for k, (name, s) in enumerate(runs):
        ax.plot(x + (k - (n - 1) / 2) * 0.12, s["joint_rms_deg"], "o",
                color=COLOR["pd"], ms=5, mec="white", mew=0.8)
    ax.set_xticks(x, JOINTS, fontsize=8)
    ax.set_ylabel("rms error [deg]")
    ax.set_ylim(bottom=0)
    ax.set_title(f"1 kHz joint PD: {n} runs with the same settings")
    ax.grid(axis="x", visible=False)
    fig.tight_layout()
    fig.savefig(out / "pd_repeats.png")
    plt.close(fig)


def fig_push(plt, pushed, unpushed, out, joint=3):
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 5.2), sharex=True)
    for run, color, label in ((unpushed, MUTED, "not pushed"),
                              (pushed, COLOR["pd"], "pushed by hand")):
        axes[0].plot(run["t"], np.degrees(run["q"][:, joint]
                                          - run["q_ref"][:, joint]),
                     color=color, lw=1.2, label=label)
        axes[1].plot(run["t"], run["tau_fb"][:, joint], color=color, lw=1.2,
                     label=label)
    axes[0].set_title(f"{JOINTS[joint]}: error under a push by hand")
    axes[0].set_ylabel("error [deg]")
    axes[1].set_title(f"{JOINTS[joint]}: PD feedback torque")
    axes[1].set_ylabel("torque [Nm]")
    axes[1].set_xlabel("time into the motion [s]")
    handles, _ = axes[0].get_legend_handles_labels()
    top_legend(fig, handles, 2)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out / "push.png")
    plt.close(fig)


def header_value(comments, line_prefix, key):
    for c in comments:
        if c.startswith(line_prefix):
            m = re.search(rf"\b{re.escape(key)}=(\S+)", c)
            if m:
                return m.group(1)
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check-fk", metavar="DIAGNOSTICS.csv")
    ap.add_argument("--out", type=pathlib.Path)
    ap.add_argument("--pd", help="the 1 kHz PD's track log")
    ap.add_argument("--position", help="position mode's hardware.csv")
    ap.add_argument("--cbp", help="current-based position's hardware.csv")
    ap.add_argument("--pd-repeat", action="append", default=[],
                    help="further PD logs with the same settings")
    ap.add_argument("--timing", help="the PD log for the timing figure "
                                     "(default: --pd)")
    ap.add_argument("--pushed", help="a PD track log with pushes by hand")
    ap.add_argument("--unpushed", help="a PD track log to compare it with")
    args = ap.parse_args(argv)
    if args.check_fk:
        return check_fk(args.check_fk)
    if not (args.out and args.pd and args.position and args.cbp):
        ap.error("--out, --pd, --position and --cbp are required")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    style(plt)
    args.out.mkdir(parents=True, exist_ok=True)

    runs = {"pd": load_pd(args.pd), "position": load_follow(args.position),
            "cbp": load_follow(args.cbp)}
    summary = {k: stats(r) for k, r in runs.items()}
    fig_joint_errors(plt, runs, args.out)
    fig_joint_angles(plt, runs, args.out)
    fig_joint_bars(plt, summary, args.out)
    fig_hand(plt, runs, summary, args.out)
    summary["motion"] = motion_facts(runs["pd"])
    summary["torque_rms_nm"] = fig_torque(plt, runs["pd"], args.out)
    summary["velocity"] = fig_velocity(plt, runs["pd"], args.out)
    summary["timing"] = fig_timing(plt, args.timing or args.pd, args.out)

    repeats = [("pd", summary["pd"])]
    for path in args.pd_repeat:
        s = stats(load_pd(path))
        repeats.append((pathlib.Path(path).stem, s))
    summary["pd_repeats"] = {name: s for name, s in repeats[1:]}
    if len(repeats) > 1:
        fig_repeats(plt, repeats, args.out)
    if args.pushed and args.unpushed:
        fig_push(plt, load_pd(args.pushed), load_pd(args.unpushed), args.out)

    (args.out / "summary.json").write_text(json.dumps(summary, indent=1))
    for key in ORDER:
        s = summary[key]
        print(f"{LABEL[key]}: hand rms {s['hand_rms_mm']:.2f} mm, largest "
              f"{s['hand_max_mm']:.2f} mm; joint rms "
              + " ".join(f"{v:.2f}" for v in s["joint_rms_deg"]))
    t = summary["timing"]
    print(f"timing: {t['cycles']} cycles, mean {t['mean_ms']:.4f} ms, "
          f"largest {t['max_ms']:.3f} ms, over 1.5 ms: {t['over_1_5_ms']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
