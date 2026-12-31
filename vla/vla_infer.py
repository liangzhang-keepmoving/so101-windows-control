"""SmolVLA local inference + safety-gated execution for SO-101 on Windows.

Usage:
  .venv\\Scripts\\python.exe vla_infer.py --model models\\smolvla_base --dry-run
  .venv\\Scripts\\python.exe vla_infer.py --model models\\smolvla_base --execute 10 --max-step 15

Safety:
  - Never executes more than --execute steps per call (default 0 = dry run).
  - Every predicted target is clamped to EEPROM limits and slew-rate limited
    relative to the physical joint position at each 30 Hz step.
  - Stops immediately on servo error or keyboard interrupt.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
import so101  # noqa: E402

MOTORS = so101.MOTORS
MAX_RES = so101.MAX_RES
CAL_PATH = ROOT / "calibration" / "so101_arm.json"


def load_cal():
    return json.loads(CAL_PATH.read_text(encoding="utf-8"))


def raw_to_state(raw: dict, cal: dict) -> np.ndarray:
    """Convert raw counts to LeRobot SO-101 state: 5 angles in deg + gripper 0-100%."""
    out = []
    for name, _ in MOTORS:
        c = cal[name]
        if name == "gripper":
            span = c["range_max"] - c["range_min"]
            out.append((raw[name] - c["range_min"]) / span * 100.0)
        else:
            mid = (c["range_min"] + c["range_max"]) / 2
            out.append((raw[name] - mid) * 360.0 / MAX_RES)
    return np.array(out, dtype=np.float32)


def state_to_raw(vals, cal: dict) -> dict:
    """Inverse of raw_to_state, clamped to calibrated limits."""
    out = {}
    for (name, _), v in zip(MOTORS, vals):
        c = cal[name]
        if name == "gripper":
            span = c["range_max"] - c["range_min"]
            raw = float(v) / 100.0 * span + c["range_min"]
        else:
            mid = (c["range_min"] + c["range_max"]) / 2
            raw = float(v) * MAX_RES / 360.0 + mid
        out[name] = int(round(max(c["range_min"], min(c["range_max"], raw))))
    return out


def read_raw_state(bus) -> dict:
    out = {}
    for name, mid in MOTORS:
        pos = bus.read("Present_Position", mid)
        if pos is None:
            raise RuntimeError(f"读取 {name} 失败")
        out[name] = pos
    return out


def grab_frames(camera: int) -> dict:
    cap = cv2.VideoCapture(camera)
    if not cap.isOpened():
        raise RuntimeError(f"无法打开摄像头 {camera}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError("摄像头抓帧失败")
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    # Full frame plus two center crops give three distinct visual tokens.
    h, w = frame.shape[:2]
    center = frame[h // 6 : 5 * h // 6, w // 6 : 5 * w // 6]
    left = frame[h // 8 : 7 * h // 8, : 3 * w // 4]
    return {"camera1": frame, "camera2": center, "camera3": left}


def build_batch(frames: dict, state: np.ndarray, task: str, rename_map: dict | None = None):
    """Build LeRobot SmolVLA observation batch matching the checkpoint's key convention."""
    batch = {
        "observation.state": torch.from_numpy(state[None]),
        "task": [task],
    }
    rename_map = rename_map or {}

    def img_tensor(i: int):
        img = frames[f"camera{i}"]
        chw = np.ascontiguousarray(img.transpose(2, 0, 1), dtype=np.float32) / 255.0
        return torch.from_numpy(chw[None])

    if "observation.images.top" in rename_map:
        # Checkpoint trained with top/wrist names; preprocessor renames them to camera1/2.
        batch["observation.images.top"] = img_tensor(1)
        batch["observation.images.wrist"] = img_tensor(2)
        batch["observation.images.camera3"] = img_tensor(3)
    else:
        for i in (1, 2, 3):
            t = img_tensor(i)
            legacy = "observation.image" if i == 1 else f"observation.image{i}"
            batch[legacy] = t
            batch[f"observation.images.camera{i}"] = t
    return batch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, help="本地 SmolVLA 权重目录")
    ap.add_argument("--camera", type=int, default=1)
    ap.add_argument("--task", default="Pick up the white tissue from the table")
    ap.add_argument("--execute", type=int, default=0, help="执行预测动作块的前 N 步，0=仅推理")
    ap.add_argument("--max-step", type=int, default=15, help="每个 30Hz 步最大 counts 变化")
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    ap.add_argument("--port", default="COM3", help="机械臂串口")
    ap.add_argument("--dump-actions", default=str(HERE / "vla_last_actions.json"))
    args = ap.parse_args()

    model_path = Path(args.model)
    if not model_path.exists():
        raise FileNotFoundError(model_path)

    print(f"device={args.device} model={model_path}", flush=True)
    from lerobot.policies.factory import make_pre_post_processors
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

    policy = SmolVLAPolicy.from_pretrained(str(model_path)).to(args.device).eval()
    preprocess, postprocess = make_pre_post_processors(
        policy.config,
        str(model_path),
        preprocessor_overrides={"device_processor": {"device": args.device}},
    )
    print("模型加载完成", flush=True)

    cal = load_cal()
    frames = grab_frames(args.camera)
    with so101.FeetechBus(args.port) as bus:
        start_raw = read_raw_state(bus)
    state = raw_to_state(start_raw, cal)
    print("当前 state(deg/%):", np.round(state, 2).tolist(), flush=True)

    pre_cfg = json.loads((model_path / "policy_preprocessor.json").read_text(encoding="utf-8"))
    rename_map = {}
    for step in pre_cfg.get("steps", []):
        if step.get("registry_name") == "rename_observations_processor":
            rename_map = step.get("config", {}).get("rename_map", {})
    batch = build_batch(frames, state, args.task, rename_map)
    t0 = time.perf_counter()
    with torch.inference_mode():
        obs = preprocess(batch)
        chunk = policy.predict_action_chunk(obs)
        actions = postprocess(chunk)
    dt = time.perf_counter() - t0
    arr = actions.detach().cpu().numpy()
    if arr.ndim == 3:
        arr = arr[0]
    print(f"推理耗时 {dt:.2f}s, 动作块 shape={arr.shape}", flush=True)
    print("前 8 步目标(deg/%):", np.round(arr[:8], 2).tolist(), flush=True)

    Path(args.dump_actions).write_text(
        json.dumps({"state": state.tolist(), "actions": arr.tolist(), "seconds": dt}, indent=2),
        encoding="utf-8",
    )

    if args.execute <= 0:
        print("dry-run：未下发任何指令", flush=True)
        return

    n = min(args.execute, arr.shape[0])
    interval = 1.0 / args.rate
    print(f"开始限速执行前 {n} 步（每步≤{args.max_step} counts, {args.rate}Hz）...", flush=True)
    with so101.FeetechBus(args.port) as bus:
        try:
            for i in range(n):
                target_raw = state_to_raw(arr[i], cal)
                cur_raw = read_raw_state(bus)
                for name, mid in MOTORS:
                    cur = cur_raw[name]
                    tgt = target_raw[name]
                    tgt = max(cur - args.max_step, min(cur + args.max_step, tgt))
                    bus.write("Goal_Position", mid, tgt)
                time.sleep(interval)
        except KeyboardInterrupt:
            print("\n用户中断", flush=True)
        finally:
            print("执行结束，最终位置:", read_raw_state(bus), flush=True)


if __name__ == "__main__":
    main()
