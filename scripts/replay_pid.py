#!/usr/bin/env python3
"""
Fast offline kinematic replay for pure sensor+odom PID (scripts/line_pid.py).

Feeds ONLY simulated 16-channel IR readings and wheel-encoder odometry
(odom_dist, odom_yaw, odom_w) to PidMissionCore
"""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from line_pid import PidMissionCore, wrap
from reflectance_model import ReflectanceFloor, rotation_matrix

START = (835, 187)
SCALE = (3.3 / 936, 4.4 / 1249)


def to_world(point):
    return point[0] * SCALE[0] - 1.65, 2.20 - point[1] * SCALE[1]


SPAWN_X, SPAWN_Y = to_world(START)
POINTS = {
    k: to_world(v)
    for k, v in {
        "Gerbang": (443, 114),
        "Kumparan": (154, 832),
        "INSPIRE": (298, 291),
        "Garis putih": (739, 675),
    }.items()
}
CHECKPOINT = {
    "Gerbang": "Tikungan luar",
    "Kumparan": "INSPIRE",
    "INSPIRE": "INSPIRE",
    "Garis putih": "Ground",
}


def footprint_clearance(pose):
    hull = (
        (-0.042, -0.023), (-0.012, -0.088), (0.012, -0.088), (0.112, -0.088),
        (0.166, -0.051), (0.166, 0.051), (0.112, 0.088), (0.012, 0.088),
        (-0.012, 0.088), (-0.042, 0.023),
    )
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return min(min(1.65 - abs(x + c * u - s * v), 2.2 - abs(y + s * u + c * v)) for u, v in hull)


class StandaloneJudge:
    def __init__(self):
        self.states = dict.fromkeys(CHECKPOINT, "belum")
        self.observed = set()
        self.checkpoint = ""
        self.finish_crossed = False
        self.min_clearance = float("inf")
        self.prev_pose = None
        # Directed checkpoint segments from route.py
        # (px, py, ux, uy) where crossing from <=0 to >0 along u within 33 mm counts
        self.cp_gates = [
            ("Tikungan luar", to_world((154, 275.5)), (0.0, -1.0)),
            ("INSPIRE", to_world((597.5, 324)), (1.0, 0.0)),
            ("Ground", to_world((243, 789)), (0.0, -1.0)),
        ]
        self.finish_left, self.finish_y = to_world((858, 908))
        self.finish_right, _ = to_world((921, 908))

    @property
    def confirmed(self):
        return list(self.states.values()).count("sah")

    def observe(self, pose):
        self.min_clearance = min(self.min_clearance, footprint_clearance(pose))
        old = self.prev_pose or pose
        self.prev_pose = pose
        x, y, yaw = pose
        angle = math.remainder(yaw - old[2], 2.0 * math.pi)
        steps = max(1, math.ceil((math.dist(old[:2], pose[:2]) + 0.16 * abs(angle)) / 0.002))

        expected = next((n for n, s in self.states.items() if s == "belum"), None)
        if expected is not None:
            px, py = POINTS[expected]
            for i in range(steps + 1):
                t = i / steps
                a = old[2] + t * angle
                dx = px - (old[0] + t * (x - old[0]))
                dy = py - (old[1] + t * (y - old[1]))
                along = dx * math.cos(a) + dy * math.sin(a) - 0.159
                across = max(0.0, abs(dy * math.cos(a) - dx * math.sin(a)) - 0.03325)
                if math.hypot(along, across) <= 0.026:
                    self.states[expected] = "menunggu_checkpoint"
                    self.observed.add(("poin", expected))
                    break

        for name, (px, py), (ux, uy) in self.cp_gates:
            if ("checkpoint", name) in self.observed:
                continue
            start = (old[0] - px) * ux + (old[1] - py) * uy
            end = (x - px) * ux + (y - py) * uy
            if start <= 0.0 < end:
                t = -start / (end - start)
                rx = old[0] + t * (x - old[0]) - px
                ry = old[1] + t * (y - old[1]) - py
                if abs(rx * uy - ry * ux) <= 0.038:
                    self.observed.add(("checkpoint", name))
                    self.checkpoint = name
                    for p_name, st in self.states.items():
                        if st == "menunggu_checkpoint" and CHECKPOINT[p_name] == name:
                            self.states[p_name] = "sah"

        if old[1] <= self.finish_y < y:
            cross_x = old[0] + (x - old[0]) * (self.finish_y - old[1]) / (y - old[1])
            if self.finish_left <= cross_x <= self.finish_right:
                self.finish_crossed = True


def simulate(floor, pid_cfg, plan_data, case=0, stress=False, delay_ticks=0,
             max_time=170.0, trace=False, rate=30.0):
    offsets = (0.0, 0.003, -0.003, 0.005, -0.005, 0.002, -0.002, 0.004, -0.004, 0.001)
    yaws = (0.0, 0.02, -0.02, 0.035, -0.035, 0.05, -0.05, 0.025, -0.025, 0.01)
    gains = (1.0, 0.98, 1.02, 0.96, 1.04, 0.94, 1.06, 0.97, 1.03, 1.0)
    fwd_gains = (1.0, 0.97, 1.03, 0.96, 1.04, 0.98, 1.02, 0.99, 1.01, 1.0)
    acc_gains = (1.0, 0.94, 1.06, 0.92, 1.08, 0.96, 1.04, 0.98, 1.02, 1.0)

    offset = offsets[case % len(offsets)]
    yaw_off = yaws[case % len(yaws)]
    ang_gain = gains[case % len(gains)]
    fwd_gain = fwd_gains[case % len(fwd_gains)] if stress else 1.0
    acc_gain = acc_gains[case % len(acc_gains)] if stress else 1.0

    rng = np.random.default_rng(925 + case)
    x, y, yaw = SPAWN_X, SPAWN_Y + offset, math.pi + yaw_off
    v, w = 0.0, 0.0
    odom_dist = 0.0
    odom_yaw = 0.0
    dt = 1.0 / float(rate)
    a_lin = 1.48 * acc_gain
    a_ang = 12.0 * acc_gain
    commands = deque([(0.0, 0.0)] * delay_ticks)

    logs = []
    def log_fn(msg):
        if trace:
            logs.append(msg)
            print(f"  [t={now:6.2f}s xy=({x:+.3f},{y:+.3f}) yaw={math.degrees(wrap(yaw)):+6.1f}] {msg}", flush=True)

    core = PidMissionCore(pid_cfg, plan_data=plan_data, logger=log_fn)
    judge = StandaloneJudge()
    now = 0.0
    peak_v = 0.0
    out_of_arena = False

    w_hist = []
    v_hist = []
    cmd_w_sign_prev = 0
    steer_reversals = 0
    dead_stop_ticks = 0

    for tick in range(int(max_time / dt)):
        now = tick * dt
        rot = rotation_matrix(math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))
        signal, valid = floor.read(np.asarray((x, y, 0.0105)), rot)
        ir_vals = np.clip(signal[0] + rng.normal(0.0, 0.003 * (case % 4), len(valid)), 0.0, 1.0)
        ir_vals[~valid] = math.nan

        judge.observe((x, y, yaw))
        if judge.min_clearance < 0.0:
            out_of_arena = True
            break

        cmd_v, cmd_w = core.step(now, ir_vals, odom_dist, odom_yaw, w)
        if core.finished:
            break

        if abs(cmd_w) > 0.15:
            sgn = 1 if cmd_w > 0.0 else -1
            if cmd_w_sign_prev != 0 and sgn != cmd_w_sign_prev:
                steer_reversals += 1
            cmd_w_sign_prev = sgn

        commands.append((cmd_v, cmd_w))
        tv, tw = commands.popleft()
        v += max(-a_lin * dt, min(a_lin * dt, tv * fwd_gain - v))
        w += max(-a_ang * dt, min(a_ang * dt, tw * ang_gain - w))
        v = max(-0.80, min(0.80, v))
        w = max(-5.0, min(5.0, w))

        v_hist.append(v)
        w_hist.append(w)
        if now >= 0.3 and abs(v) < 0.02 and abs(w) < 0.15:
            dead_stop_ticks += 1

        peak_v = max(peak_v, abs(v))
        x += v * dt * math.cos(yaw + w * dt / 2.0)
        y += v * dt * math.sin(yaw + w * dt / 2.0)
        yaw = wrap(yaw + w * dt)
        odom_dist += abs(v) * dt
        odom_yaw = wrap(odom_yaw + w * dt)

    v_arr = np.asarray(v_hist, dtype=float)
    w_arr = np.asarray(w_hist, dtype=float)
    rms_lin_accel = float(np.sqrt(np.mean(np.square(np.diff(v_arr) / dt)))) if len(v_arr) >= 2 else 0.0
    rms_ang_jerk = float(np.sqrt(np.mean(np.square(np.diff(w_arr, n=2) / (dt * dt))))) if len(w_arr) >= 3 else 0.0
    steer_reversals_hz = float(steer_reversals / max(1e-6, now))
    dead_stop_s = float(dead_stop_ticks * dt)

    ok = (
        core.finished
        and not out_of_arena
        and judge.confirmed == 4
        and judge.finish_crossed
    )
    state = "finished" if ok else ("out_of_arena" if out_of_arena else ("incomplete" if core.finished else "timeout"))
    return {
        "case": case,
        "state": state,
        "time": round(now, 3),
        "points": judge.confirmed,
        "objectives": dict(judge.states),
        "checkpoint": judge.checkpoint,
        "finish_crossed": judge.finish_crossed,
        "min_clearance_m": round(judge.min_clearance, 4),
        "final_step": core.step_index,
        "final_step_name": core.steps[min(core.step_index, len(core.steps) - 1)].get("name", "") if core.steps else "",
        "final_xy": (round(x, 3), round(y, 3)),
        "final_yaw_deg": round(math.degrees(yaw), 1),
        "peak_v": round(peak_v, 3),
        "odom_dist": round(odom_dist, 3),
        "rms_ang_jerk": round(rms_ang_jerk, 3),
        "rms_lin_accel": round(rms_lin_accel, 3),
        "steer_reversals_hz": round(steer_reversals_hz, 3),
        "dead_stop_s": round(dead_stop_s, 3),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plan", type=Path, default=ROOT / "config" / "krpy_pid_plan.yaml")
    parser.add_argument("--pid-config", type=Path, default=ROOT / "config" / "line_pid.yaml")
    parser.add_argument("--cases", type=int, default=10)
    parser.add_argument("--case", type=int, default=None, help="Run a single specific case index")
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--delay-ticks", type=int, default=0)
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--max-time", type=float, default=160.0)
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()

    floor = ReflectanceFloor(ROOT / "worlds/Arena_KRPY_Separuh/assets/arena_track.png")
    raw_cfg = yaml.safe_load(args.pid_config.read_text(encoding="utf-8"))
    pid_cfg = raw_cfg.get("line_pid", {}).get("ros__parameters", raw_cfg)
    plan_data = yaml.safe_load(args.plan.read_text(encoding="utf-8")) if args.plan and args.plan.exists() else None

    case_ids = [args.case] if args.case is not None else list(range(args.cases))
    rows = []
    for c in case_ids:
        row = simulate(
            floor, pid_cfg, plan_data, case=c, stress=args.stress,
            delay_ticks=args.delay_ticks, max_time=args.max_time, trace=args.trace, rate=args.rate,
        )
        rows.append(row)
        print(
            f"case={c} state={row['state']:12s} t={row['time']:6.2f}s pts={row['points']}/4 "
            f"fin={row['finish_crossed']} clr={row['min_clearance_m']:+.3f}m "
            f"jerk={row['rms_ang_jerk']:6.1f} lacc={row['rms_lin_accel']:5.2f} "
            f"rev={row['steer_reversals_hz']:5.2f}Hz stop={row['dead_stop_s']:4.2f}s "
            f"step={row['final_step']:02d} ({row['final_step_name']}) xy={row['final_xy']}",
            flush=True,
        )
        if args.trace:
            print(f"  objectives={row['objectives']} cp={row['checkpoint']!r}", flush=True)
    if rows:
        passed = sum(1 for r in rows if r["state"] == "finished")
        mean_t = sum(r["time"] for r in rows) / len(rows)
        mean_jerk = sum(r["rms_ang_jerk"] for r in rows) / len(rows)
        mean_lacc = sum(r["rms_lin_accel"] for r in rows) / len(rows)
        mean_rev = sum(r["steer_reversals_hz"] for r in rows) / len(rows)
        mean_stop = sum(r["dead_stop_s"] for r in rows) / len(rows)
        print(
            f"SUMMARY ({len(rows)} cases @ {args.rate:.0f}Hz): passed={passed}/{len(rows)} "
            f"avg_t={mean_t:.2f}s avg_jerk={mean_jerk:.1f} avg_lacc={mean_lacc:.2f} "
            f"avg_rev={mean_rev:.2f}Hz avg_dead_stop={mean_stop:.2f}s",
            flush=True,
        )
    if args.output:
        args.output.write_text(json.dumps(rows, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
