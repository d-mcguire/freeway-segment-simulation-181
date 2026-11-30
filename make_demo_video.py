"""Animated demonstration: baseline (0% CV) vs 70% CV, same seed, same braking event.

Each vehicle is colored by how much speed it lost compared with the SAME vehicle in a
matched run without the braking event (the paired-trajectory idea used in the analysis).
Gray = unaffected; yellow to dark red = speed lost (m/s).

Step 1 (once; the script does this itself if the folders are missing):
    python3 run_simulation.py --penetrations 0 0.7 --seeds 1 --disturbance-mile 1.0 --trajectories --out demo_runs
    python3 run_simulation.py --penetrations 0 0.7 --seeds 1 --disturbance-mile 1.0 --trajectories --no-disturbance --out demo_ctrl
Step 2: render
    python3 make_demo_video.py                         # writes demo_video.mp4 (about 90 s)
    python3 make_demo_video.py --start 590 --end 650   # short preview

Needs matplotlib, numpy, pandas and ffmpeg (writes a .gif if ffmpeg is missing).
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
import pandas as pd

MILE_M = 1609.344
ROAD_M = 3 * MILE_M
RAMP_M = 2.5 * MILE_M
DMAX = 3.0                      # speed loss (m/s) that maps to the darkest red
AFFECTED_MPS = 1.0              # same threshold as the report's "affected" definition
CMAP = plt.get_cmap("YlOrRd")
GRAY = np.array([0.62, 0.64, 0.67, 1.0])
BAR = [(-0.5, -1.0), (0.5, -1.0), (0.5, 1.0), (-0.5, 1.0)]


def load(folder):
    f = Path(folder)
    traj = pd.read_csv(f / "trajectories.csv")
    out = dict(by_t={t: g.set_index("vehicle_id") for t, g in traj.groupby("time_s")})
    if (f / "queues.csv").exists():
        out["queues"] = pd.read_csv(f / "queues.csv")
    if (f / "disturbance_event.csv").exists():
        ev = pd.read_csv(f / "disturbance_event.csv")
        if len(ev):
            out["event"] = ev.iloc[0]
    out["summ"] = json.loads((f / "summary.json").read_text())
    last = traj.groupby("vehicle_id").agg(t_last=("time_s", "max"), p_last=("position_m", "max"))
    out["exits"] = np.sort(last[last.p_last > ROAD_M - 60].t_last.values)
    return out


def state_at(run, tau):
    t0 = np.floor(tau)
    a = tau - t0
    g0, g1 = run["by_t"].get(t0), run["by_t"].get(t0 + 1.0)
    if g0 is None:
        return pd.DataFrame(columns=["position_m", "speed_mps", "is_cv", "is_disturbance"])
    if g1 is None or a < 1e-9:
        return g0[["position_m", "speed_mps", "is_cv", "is_disturbance"]]
    j = g0.join(g1, how="inner", lsuffix="0", rsuffix="1")
    out = pd.DataFrame(index=j.index)
    out["position_m"] = j.position_m0 * (1 - a) + j.position_m1 * a
    out["speed_mps"] = j.speed_mps0 * (1 - a) + j.speed_mps1 * a
    out["is_cv"] = j.is_cv0
    out["is_disturbance"] = j.is_disturbance0
    return out


def queue_at(run, tau):
    q = run["queues"]
    m = q.time_s <= tau
    row = q[m].iloc[-1] if m.any() else q.iloc[0]
    return int(row.mainline_queue), int(row.ramp_queue)


def deficits(brake, ctrl, tau):
    """Speed lost by each vehicle vs the matched no-braking run (m/s, >= 0)."""
    s, c = state_at(brake, tau), state_at(ctrl, tau)
    j = s.join(c[["speed_mps"]], how="left", rsuffix="_ctrl")
    j["deficit"] = (j.speed_mps_ctrl - j.speed_mps).fillna(0.0).clip(lower=0.0)
    return j


def affected_counts(brake, ctrl, t_brake, t_end):
    """Cumulative number of followers (upstream of the braking vehicle at the event) whose
    speed fell at least AFFECTED_MPS below their matched no-braking speed."""
    s0 = brake["by_t"][float(t_brake)]
    dist_id = int(brake["event"].vehicle_id)
    followers = set(s0.index[s0.position_m < s0.position_m[dist_id]])
    seen, out = set(), {}
    for t in np.arange(float(t_brake), t_end + 1):
        if t in brake["by_t"] and t in ctrl["by_t"]:
            j = deficits(brake, ctrl, t)
            seen |= set(j.index[(j.deficit >= AFFECTED_MPS)]) & followers
        out[t] = len(seen)
    return out, len(followers)


def draw_road(ax, title):
    ax.set_xlim(-60, ROAD_M + 60)
    ax.set_ylim(-3.2, 2.6)
    ax.axis("off")
    ax.add_patch(plt.Rectangle((0, -1.15), ROAD_M, 2.3, color="#3a3a3a", zorder=0))
    ax.plot([RAMP_M - 520, RAMP_M], [-2.9, -1.15], color="#3a3a3a", lw=14, solid_capstyle="butt", zorder=0)
    ax.text(RAMP_M - 560, -2.9, "ON-RAMP", ha="right", va="center", fontsize=9, color="#555")
    for m in (0, 0.5, 1, 1.5, 2, 2.5, 3):
        ax.plot([m * MILE_M] * 2, [1.15, 1.4], color="#777", lw=1)
        ax.text(m * MILE_M, 1.55, f"{m:g} mi", ha="center", fontsize=8, color="#555")
    for k, m in enumerate((1.0, 2.0, 2.4, 2.8), 1):
        ax.plot([m * MILE_M] * 2, [-1.15, 1.15], color="#ff8c00", lw=2, zorder=2)
        ax.text(m * MILE_M, -1.45, f"D{k}", ha="center", fontsize=8, color="#ff8c00", fontweight="bold")
    ax.text(0, 2.25, title, fontsize=14, fontweight="bold", ha="left")


def ensure_runs(args):
    for folder, extra in ((args.runs, []), (args.ctrl, ["--no-disturbance"])):
        if not (Path(folder) / "runs_summary.csv").exists():
            print(f"Creating {folder} (about 10 s)...")
            subprocess.run([sys.executable, "run_simulation.py", "--penetrations", "0", "0.7",
                            "--seeds", str(args.seed), "--disturbance-mile", "1.0",
                            "--trajectories", "--out", folder] + extra, check=True)


def find(folder, scenario, seed):
    cands = sorted(Path(folder).glob(f"{scenario}*/seed_{seed}"))
    if not cands:
        raise SystemExit(f"No {scenario} run found in {folder}")
    return cands[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default="demo_runs")
    ap.add_argument("--ctrl", default="demo_ctrl")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--start", type=float, default=570.0)
    ap.add_argument("--end", type=float, default=750.0)
    ap.add_argument("--speedup", type=float, default=2.0, help="simulated seconds per video second")
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--out", default="demo_video.mp4")
    args = ap.parse_args()
    ensure_runs(args)

    pair = {}
    for key, sc in (("base", "fixed_cv00"), ("cv", "fixed_cv70")):
        pair[key] = (load(find(args.runs, sc, args.seed)), load(find(args.ctrl, sc, args.seed)))
    t_brake = float(pair["base"][0]["event"].start_time_s)
    brake_len = float(pair["base"][0]["event"].braking_steps) * float(pair["base"][0]["summ"]["dt"])
    aff = {k: affected_counts(v[0], v[1], t_brake, args.end) for k, v in pair.items()}

    fig = plt.figure(figsize=(16, 9), dpi=100)
    fig.text(0.5, 0.965, "Freeway simulation: baseline (0% CV) vs 70% connected vehicles",
             ha="center", fontsize=20, fontweight="bold")
    fig.text(0.5, 0.925, f"Same seed, same demand, same braking event (-2 m/s² for 3 s at mile 1.0, "
             f"t = {t_brake:.0f} s).  ▼ = braking vehicle", ha="center", fontsize=12, color="#444")
    axes = [fig.add_axes([0.03, 0.56, 0.94, 0.33]), fig.add_axes([0.03, 0.2, 0.94, 0.33])]
    for ax, t in zip(axes, ["Baseline: 0% CV (all human-driven)",
                            "70% CV (blue outline = connected vehicle)"]):
        draw_road(ax, t)
    sm = plt.cm.ScalarMappable(cmap=CMAP, norm=plt.Normalize(0, DMAX))
    cax = fig.add_axes([0.30, 0.115, 0.40, 0.014])
    cb = fig.colorbar(sm, cax=cax, orientation="horizontal")
    cb.set_label("Speed lost vs. the same vehicle without braking (m/s);  gray = unaffected", fontsize=10)
    caption = fig.text(0.5, 0.03, "", ha="center", fontsize=16, fontweight="bold")
    clock = fig.text(0.97, 0.965, "", ha="right", fontsize=14, family="monospace")
    fig.text(0.97, 0.935, f"{args.speedup:g}x speed", ha="right", fontsize=10, color="#666")

    arts = []
    for ax in axes:
        hdv = ax.scatter([0], [0], marker=BAR, s=60, linewidths=0, zorder=3)
        cvs = ax.scatter([0], [0], marker=BAR, s=60, edgecolors="#0033cc", linewidths=1.4, zorder=4)
        brk = ax.scatter([], [], marker="v", s=140, color="black", zorder=6)
        rq = ax.scatter([], [], marker="o", s=22, color="#d2691e", zorder=5)
        txt = ax.text(0, -2.2, "", ha="left", va="center", fontsize=12, family="monospace")
        txt2 = ax.text(0, -2.85, "", ha="left", va="center", fontsize=13, family="monospace",
                       fontweight="bold", color="#b00020")
        arts.append((hdv, cvs, brk, rq, txt, txt2))

    def colors(d):
        rgba = CMAP(np.clip(d / DMAX, 0, 1))
        rgba[d < 0.3] = GRAY
        return rgba

    exits0 = {k: int(np.searchsorted(v[0]["exits"], args.start)) for k, v in pair.items()}
    n_frames = int((args.end - args.start) / args.speedup * args.fps)

    def update(i):
        tau = args.start + i * args.speedup / args.fps
        clock.set_text(f"t = {tau:6.1f} s")
        if tau < t_brake:
            caption.set_text("Nominal flow")
            caption.set_color("#333")
        elif tau < t_brake + brake_len + 2:
            caption.set_text("Braking event: one human-driven vehicle brakes")
            caption.set_color("#b00020")
        else:
            caption.set_text("Speed loss propagates upstream through the following vehicles")
            caption.set_color("#b00020")
        for key, (hdv, cvs, brk, rq, txt, txt2) in zip(("base", "cv"), arts):
            brake_run, ctrl_run = pair[key]
            j = deficits(brake_run, ctrl_run, tau)
            if len(j):
                h, c = j[j.is_cv == 0], j[j.is_cv == 1]
                hdv.set_offsets(np.c_[h.position_m, np.zeros(len(h))])
                hdv.set_facecolors(colors(h.deficit.values))
                cvs.set_offsets(np.c_[c.position_m, np.zeros(len(c))])
                cvs.set_facecolors(colors(c.deficit.values))
                d = j[j.is_disturbance == 1]
                show = len(d) and (t_brake - 3 <= tau <= t_brake + 40)
                brk.set_offsets(np.c_[d.position_m, np.full(len(d), 1.95)] if show else np.empty((0, 2)))
            mq, rqn = queue_at(brake_run, tau)
            xs = np.array([RAMP_M - 45 - 38 * k for k in range(min(rqn, 13))])
            ys = -1.15 - (RAMP_M - xs) / 520.0 * 1.75
            rq.set_offsets(np.c_[xs, ys] if len(xs) else np.empty((0, 2)))
            ex = int(np.searchsorted(brake_run["exits"], tau)) - exits0[key]
            txt.set_text(f"Waiting to enter: {mq:3d}   Ramp queue: {rqn:3d}   Exited since start: {ex:3d}")
            counts, nfol = aff[key]
            n = counts.get(float(np.floor(tau)), 0) if tau >= t_brake else 0
            txt2.set_text(f"Followers slowed by >= {AFFECTED_MPS:g} m/s: {n:3d} / {nfol}")
        return []

    out = Path(args.out)
    if shutil.which("ffmpeg"):
        writer = animation.FFMpegWriter(fps=args.fps, bitrate=6000, codec="libx264",
                                        extra_args=["-pix_fmt", "yuv420p"])
    else:
        out = out.with_suffix(".gif")
        writer = animation.PillowWriter(fps=min(args.fps, 10))
        print("ffmpeg not found; writing a GIF instead.")
    ani = animation.FuncAnimation(fig, update, frames=n_frames, blit=False)
    print(f"Rendering {n_frames} frames ({n_frames / args.fps:.0f} s of video)...")
    ani.save(out, writer=writer)
    print("wrote", out)


if __name__ == "__main__":
    main()