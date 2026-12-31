# SO-101 Windows Kit

### Drive a real SO-101 robotic arm on Windows — from first torque-on to local SmolVLA inference.

[![Python 3.12+](https://img.shields.io/badge/Python-3.12%2B-blue.svg)](https://www.python.org/)
[![Windows 10/11](https://img.shields.io/badge/Windows-10%2F11-0078D6.svg)](https://www.microsoft.com/windows)
[![LeRobot](https://img.shields.io/badge/LeRobot-v0.6%2Fv0.7-orange.svg)](https://github.com/huggingface/lerobot)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Runtime dependency](https://img.shields.io/badge/runtime-pyserial%20only-brightgreen.svg)](requirements.txt)

> **中文文档**：[README_zh.md](README_zh.md) · **实验记录**：[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md)

---

## Why download this?

Most SO-101 tutorials assume **Ubuntu 22.04 + conda + PyTorch + CUDA** before you can even turn on a servo. This repo takes a different route:

- **Windows-native, zero heavy dependencies for control.** The Feetech STS3215 / SCS Protocol 0 stack is implemented directly in `pyserial` — installing takes seconds, not an afternoon.
- **100% compatible with LeRobot v0.6.0.** Register map, signed-magnitude encoding, calibration JSON and angle normalization match LeRobot exactly, so the exported calibration can be dropped into a future LeRobot install.
- **Safety by design.** Torque-on aligns `Goal_Position` to the physical position first (no arm snap); every command is limit-clamped and slew-rate limited; instant emergency stop; single-process COM lock.
- **More than "hello world".** Single-joint move, fixed & reproducible random trajectories, camera-based paper detection, and **offline SmolVLA (450M) inference with gated real-robot execution**.
- **Small & honest.** The repo is ~300 KB (no weight files, no junk). Both the wins and the failed tissue grasp are documented with root causes.

---

## 60-second quick start

> Goal: get all 6 servos online and holding position without any sudden movement.

```powershell
# 1. Get the code (~300 KB, no model weights included)
git clone https://github.com/liangzhang-keepmoving/so101-windows-control.git
cd so101-windows-control

# 2. Plug in the arm's USB cable AND the external power adapter, then find the COM port
#    (Device Manager -> Ports -> "USB-Enhanced-SERIAL CH343 (COMx)")
.\setup.ps1                                   # creates .venv, installs pyserial, scans ports

# 3. Verify all 6 motors respond
.venv\Scripts\python.exe so101.py find-port
.venv\Scripts\python.exe so101.py status

# 4. Turn on torque (or just double-click start.bat)
.venv\Scripts\python.exe so101.py start
```

**Panic button — always available:**

```powershell
.venv\Scripts\python.exe so101.py stop        # or double-click stop.bat -> torque off on all 6 axes
```

> If `setup.ps1` cannot find Python or `uv`, install Python 3.12+ and `uv` (`irm https://astral.sh/uv/install.ps1 | iex`), or set `$env:SO101_PYTHON` / `$env:SO101_UV` explicitly.

---

## Verified on real hardware

Tested 2026-12-31 on a single SO-101 follower arm:

| Item | Measured |
|---|---|
| Serial port | `COM3`, USB-Enhanced-SERIAL CH343 (VID `1A86`, PID `55D3`) |
| Bus | 6 × Feetech STS3215, SCS Protocol 0, **1,000,000 bps** |
| Joints | `1 shoulder_pan` · `2 shoulder_lift` · `3 elbow_flex` · `4 wrist_flex` · `5 wrist_roll` · `6 gripper` |
| Bus voltage / temp | 4.8–4.9 V, 26–29 °C (external power recommended) |
| Calibration | Exported from servo EEPROM → `calibration/so101_arm.json` (LeRobot-compatible) |
| Startup | Position mode + PID(16/0/32), all 6 axes torque-on, **no jump**; gripper 7.6% → 25% → 7.6% round-trip OK |
| Random trajectory | Seed `20261231`, 8 waypoints, 10%–90% safe band, completed and held steady |
| VLA on CPU | `smolvla_so101_tray_v1`: 1.5–1.8 s per 50-step action chunk on CPU |

**Honest result on tissue grasping:** the fine-tuned VLA policy converged the gripper from ~150 px to ~25 px from the tissue edge over 55 rate-limited steps, but **did not pick it up**. Cause: that checkpoint expects a fixed top-down `top` camera plus a wrist camera, while the test setup had one camera moving with the arm — and the training target is a rigid tray object, not a flat tissue. The full analysis (and what to change) is in [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md).

---

## Architecture

```mermaid
flowchart LR
    subgraph HW["Hardware"]
        ARM["SO-101 follower<br/>6 x STS3215 @ 1 Mbps"]
        CAM["USB camera"]
    end

    subgraph CTRL["Control layer (pyserial only)"]
        BUS["FeetechBus<br/>SCS Protocol 0"]
        SAFE["Safety gate<br/>limit clamp + slew rate + COM lock"]
        CLI["so101.py CLI<br/>start / stop / move / trajectory / calibrate"]
    end

    subgraph VISION["Vision & policy (optional)"]
        DET["vision.py<br/>white quadrilateral detection"]
        VLA["vla_infer.py<br/>SmolVLA 450M offline inference"]
    end

    ARM <--> BUS
    BUS --> SAFE
    SAFE --> CLI
    CAM --> DET
    CAM --> VLA
    CLI -->|"raw counts"| SAFE
    VLA -->|"50-step action chunk"| SAFE
```

Only the control layer is needed to move the arm; vision and VLA are independent, opt-in modules.

---

## Recipes (copy & paste)

### 1. Move the big arm once (`shoulder_lift`, ID 2)

```powershell
.venv\Scripts\python.exe so101.py start
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 980 --step 10 --delay 0.04
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 860 --step 10 --delay 0.04
```
`--step 10 --delay 0.04` = at most 10 counts every 40 ms. You can also use `--deg 10` or `--pct 50`.

### 2. Play a fixed trajectory (always dry-run first)

```powershell
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --dry-run
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --repeat 1 --return-to-start
```

Trajectory files are plain JSON. `relative: true` means offsets from the starting pose (safe to reuse at any pose); `false` means absolute counts (0–4095):

```json
{
  "relative": true,
  "segment_time_s": 1.2,
  "waypoints": [
    {"shoulder_lift": 120, "gripper": 100},
    {"shoulder_lift": 0, "gripper": 0}
  ]
}
```

### 3. Generate & run a bigger reproducible random trajectory

```powershell
.venv\Scripts\python.exe trajectories\generate_random.py --seed 20261231 --points 8 --segment-time 1.6
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --dry-run
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --repeat 1
# Resume from a specific waypoint if interrupted:
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --from-waypoint 6 --to-waypoint 8
```

### 4. Local SmolVLA inference (weights not in repo)

```powershell
cd vla
# Follow vla/README.md to download smolvla_base or smolvla_so101_tray (~907 MB each)
$env:HF_HUB_OFFLINE = "1"; $env:TRANSFORMERS_OFFLINE = "1"
.venv\Scripts\python.exe vla_infer.py --model models\smolvla_so101_tray --device cpu `
  --task "Pick up the object and put it in the tray" --execute 10 --max-step 15 --rate 30
```

`--execute 0` (default) = inference only, no motion sent. When executing, each predicted target is limit-clamped and slew-rate limited relative to the actual joint position at 30 Hz.

### 5. All commands at a glance

| Command | What it does |
|---|---|
| `so101.py find-port` | Locate the COM port where IDs 1–6 all answer |
| `so101.py status` | Print positions, angles/%, torque, voltage, temperature, calibration |
| `so101.py start [--hold]` | Torque-on safely; `--hold` monitors until Ctrl+C |
| `so101.py stop` | **Emergency stop** — torque off on all axes |
| `so101.py move --joint <name> --deg/--pct/--raw <v>` | Single-joint move |
| `so101.py trajectory --file <json> [--dry-run]` | Waypoint playback |
| `so101.py calibrate --id so101_arm` | Interactive LeRobot-style calibration |
| `so101.py export-calibration` / `load-calibration` | Sync EEPROM ↔ JSON |
| `so101.py home` / `demo` / `snapshot` / `teleop` | Home, small demo, pose dump, leader-follower teleop |

---

## Safety notes (please read before powering on)

- **Support the arm by hand** on the first torque-on and keep the workspace clear.
- **Gravity sag:** near its mechanical limits, the SO-101 shoulder can slowly sag with PID(16/0/32). If it oscillates, run `so101.py stop` immediately, hold the arm, and use smaller increments (≤150 counts per joint).
- **Gripper overload:** closing below ~1650 counts (limit 1617) trips the STS3215 overload flag `0x20`. **Keep gripper commands above 1800 counts.** Recovery procedure is in [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md).
- **Never run two control processes at once:** `so101.lock` enforces a single owner of the serial port.
- **Power:** USB alone measured 4.8–4.9 V. Use the arm's external power adapter for stable 1 Mbps communication.

---

## Repository layout

```
.
├── so101.py                   # Protocol stack + CLI (control, calibration, trajectories, E-stop)
├── probe.py                   # Baud-rate / servo-ID scanner
├── vision.py, camera_probe.py # Paper detection & camera utilities
├── setup.ps1                  # One-shot Windows venv setup
├── start.bat / status.bat / stop.bat
├── calibration/so101_arm.json # Real EEPROM calibration (LeRobot v0.6.0 format)
├── trajectories/              # Fixed + seeded random trajectories and generator
├── ref/                       # LeRobot v0.6.0 tables.py / feetech.py / so_follower.py
├── vla/                       # SmolVLA downloaders, offline inference, safety gate
└── docs/EXPERIMENTS.md        # Full lab log, failures and root causes
```

---

## Going further

- Need Ubuntu + full LeRobot training / recording? See [JereoZero/so101-real](https://github.com/JereoZero/so101-real). This repo's `calibration/so101_arm.json` can be reused directly.
- To actually grasp the tissue: mount a fixed top-down camera, add a wrist camera to match the VLA training layout, or collect ~50 demonstrations and fine-tune `smolvla_base` (action expert only).
- To speed up VLA: install CUDA PyTorch (`uv pip install --reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128`).

## License & credits

MIT — see [LICENSE](LICENSE). Built on [huggingface/lerobot](https://github.com/huggingface/lerobot) and [JereoZero/so101-real](https://github.com/JereoZero/so101-real); VLA checkpoints from [lerobot/smolvla_base](https://huggingface.co/lerobot/smolvla_base) and [digas99/smolvla_so101_tray_v1](https://huggingface.co/digas99/smolvla_so101_tray_v1).
