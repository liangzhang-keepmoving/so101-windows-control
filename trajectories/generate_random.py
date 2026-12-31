#!/usr/bin/env python3
"""Generate a reproducible random SO-101 joint-space trajectory.

Samples inside a shrunk safe range derived from calibration/so101_arm.json,
so every waypoint stays away from hard limits even with gravity sag.

Example:
  python generate_random.py --seed 20261231 --points 8 --output random_walk.json
"""

from __future__ import annotations

import argparse
import json
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CALIB = ROOT / "calibration" / "so101_arm.json"

MOTOR_ORDER = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]


def main():
    p = argparse.ArgumentParser(description="生成可复现的 SO-101 随机轨迹")
    p.add_argument("--seed", type=int, default=20261231, help="随机种子，固定即可复现")
    p.add_argument("--points", type=int, default=8, help="随机关键点数量")
    p.add_argument("--segment-time", type=float, default=1.6, help="每段时长（秒）")
    p.add_argument("--max-delta", type=int, default=450, help="相邻关键点单关节最大变化 counts")
    p.add_argument("--margin-ratio", type=float, default=0.12, help="距限位的安全内缩比例")
    p.add_argument("--output", default=str(HERE / "random_walk.json"))
    args = p.parse_args()

    cal = json.loads(CALIB.read_text(encoding="utf-8"))
    rng = random.Random(args.seed)

    safe_ranges = {}
    for name in MOTOR_ORDER:
        c = cal[name]
        lo, hi = c["range_min"], c["range_max"]
        span = hi - lo
        margin = max(120, int(span * args.margin_ratio))
        safe_ranges[name] = (lo + margin, hi - margin)

    waypoints = []
    prev = {n: None for n in MOTOR_ORDER}
    for _ in range(args.points):
        wp = {}
        for name in MOTOR_ORDER:
            lo, hi = safe_ranges[name]
            # Cover a wide portion of the safe range (10%-90%) for a noticeable motion
            target = int(lo + (hi - lo) * rng.uniform(0.10, 0.90))
            if prev[name] is not None:
                target = max(prev[name] - args.max_delta, min(prev[name] + args.max_delta, target))
            wp[name] = max(lo, min(hi, target))
        waypoints.append(wp)
        prev = wp

    spec = {
        "name": f"随机轨迹 seed={args.seed} ({args.points} 点, 安全区内大幅运动)",
        "seed": args.seed,
        "relative": False,
        "segment_time_s": args.segment_time,
        "waypoints": waypoints,
    }
    out = Path(args.output)
    out.write_text(json.dumps(spec, indent=2, ensure_ascii=False), encoding="utf-8")
    print("已生成:", out)
    print(f"种子={args.seed} | 绝对坐标模式 | 每段 {args.segment_time}s | 相邻步幅 <= {args.max_delta} counts")
    print("安全区间:", {n: safe_ranges[n] for n in MOTOR_ORDER})
    for i, wp in enumerate(waypoints):
        print(f"  P{i}: " + " ".join(f"{n[:6]}={wp[n]}" for n in MOTOR_ORDER))


if __name__ == "__main__":
    main()
