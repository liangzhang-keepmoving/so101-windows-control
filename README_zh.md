# SO-101 Windows 上手套件

### 在 Windows 上驱动真实 SO-101 机械臂：从第一次上电到本机 SmolVLA 推理

[![Python 3.12+](https://img.shields.io/badge/Python-3.12%2B-blue.svg)](https://www.python.org/)
[![Windows 10/11](https://img.shields.io/badge/Windows-10%2F11-0078D6.svg)](https://www.microsoft.com/windows)
[![LeRobot](https://img.shields.io/badge/LeRobot-v0.6%2Fv0.7-orange.svg)](https://github.com/huggingface/lerobot)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![运行时依赖](https://img.shields.io/badge/运行时-仅%20pyserial-brightgreen.svg)](requirements.txt)

> **English**：[README.md](README.md) · **完整实验记录**：[docs/EXPERIMENTS.md](docs/EXPERIMENTS.md)

---

## 为什么要下载这个项目？

绝大多数 SO-101 教程默认你先装好 **Ubuntu 22.04 + conda + PyTorch + CUDA**，连上电前就得折腾半天。这个项目换了一条路：

- **原生 Windows，控制层零重量依赖**：直接用 `pyserial` 实现 Feetech STS3215 / SCS 协议 0，装依赖只要几秒钟。
- **与 LeRobot v0.6.0 完全对齐**：寄存器表、符号幅值编码、校准 JSON、角度归一化公式一致，导出的校准文件以后可直接喂给 LeRobot。
- **安全是写进代码里的**：开扭矩前先把目标位置对齐当前物理位置（不会甩臂）；每条指令都做限位裁剪 + 限速；一键急停；单进程串口锁。
- **不止"动一下"**：单关节移动、固定轨迹、可复现的大幅随机轨迹、摄像头纸张检测，以及**离线 SmolVLA 450M 推理 + 限速真机执行**。
- **轻量且诚实**：仓库约 300 KB，不放模型权重和杂物；成功与失败的夹纸巾实验都记录了根因，不粉饰。

---

## 60 秒跑起来

> 目标：让 6 个舵机全部在线、平稳保持当前姿态，不发生任何突然移动。

```powershell
# 1. 下载代码（约 300 KB，不含模型权重）
git clone https://github.com/liangzhang-keepmoving/so101-windows-control.git
cd so101-windows-control

# 2. 接上 USB 数据线 AND 外部电源适配器，确认 COM 口
#    （设备管理器 → 端口 → "USB-Enhanced-SERIAL CH343 (COMx)"）
.\setup.ps1                                   # 建 .venv、装 pyserial、扫端口

# 3. 确认 6 个电机都有应答
.venv\Scripts\python.exe so101.py find-port
.venv\Scripts\python.exe so101.py status

# 4. 开扭矩（也可以直接双击 start.bat）
.venv\Scripts\python.exe so101.py start
```

**随时可用的急停键**：

```powershell
.venv\Scripts\python.exe so101.py stop        # 或双击 stop.bat，6 轴立即泄力
```

> 若 `setup.ps1` 找不到 Python / uv，请先安装 Python 3.12+ 与 `uv`（`irm https://astral.sh/uv/install.ps1 | iex`），或用 `$env:SO101_PYTHON` / `$env:SO101_UV` 指定路径。

---

## 真机实测数据

2026-12-31 在单条 SO-101 从臂上完成验证：

| 项目 | 实测值 |
|---|---|
| 串口 | `COM3`，CH343（VID `1A86`，PID `55D3`） |
| 总线 | 6 × Feetech STS3215，SCS 协议 0，**1,000,000 bps** |
| 关节 | `1 shoulder_pan` · `2 shoulder_lift` · `3 elbow_flex` · `4 wrist_flex` · `5 wrist_roll` · `6 gripper` |
| 电压 / 温度 | 4.8–4.9 V，26–29 °C（建议外接电源） |
| 校准 | 从 EEPROM 导出 → `calibration/so101_arm.json`（LeRobot 兼容） |
| 启动 | 位置模式 + PID(16/0/32)，6 轴开扭矩**无跳变**；夹爪 7.6% → 25% → 7.6% 往返通过 |
| 随机轨迹 | 种子 `20261231`，8 个关键点，10%–90% 安全区，完整跑完并稳定停住 |
| VLA 推理 | `smolvla_so101_tray_v1` 在 CPU 上约 1.5–1.8 s / 50 步动作块 |

**关于夹纸巾的诚实结论**：微调 VLA 策略在 55 步限速执行中把夹爪从距纸巾约 150 px 收敛到约 25 px，但**最终没夹起来**。原因是该策略训练时用固定的俯视 `top` 相机 + 腕部 `wrist` 相机，而实测只有一个随臂移动的摄像头；且训练目标是托盘里的硬质物件，不是贴桌薄纸。完整分析与改进方案见[实验记录](docs/EXPERIMENTS.md)。

---

## 结构一览

```mermaid
flowchart LR
    subgraph HW["硬件"]
        ARM["SO-101 从臂<br/>6 × STS3215 @ 1 Mbps"]
        CAM["USB 摄像头"]
    end

    subgraph CTRL["控制层（仅 pyserial）"]
        BUS["FeetechBus<br/>SCS 协议 0"]
        SAFE["安全闸门<br/>限位裁剪 + 限速 + 串口锁"]
        CLI["so101.py 命令行<br/>start / stop / move / trajectory / calibrate"]
    end

    subgraph VISION["视觉与策略（可选）"]
        DET["vision.py<br/>白色四边形检测"]
        VLA["vla_infer.py<br/>SmolVLA 450M 离线推理"]
    end

    ARM <--> BUS
    BUS --> SAFE
    SAFE --> CLI
    CAM --> DET
    CAM --> VLA
    CLI -->|"原始 counts"| SAFE
    VLA -->|"50 步动作块"| SAFE
```

只让机械臂动起来只需要控制层；视觉和 VLA 是独立的可选模块。

---

## 直接复制就能用的配方

### 1. 让大臂动一下（`shoulder_lift`，ID 2）

```powershell
.venv\Scripts\python.exe so101.py start
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 980 --step 10 --delay 0.04
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 860 --step 10 --delay 0.04
```
`--step 10 --delay 0.04` = 每 40 ms 最多变化 10 counts；也可以用 `--deg 10` 或 `--pct 50`。

### 2. 回放固定轨迹（务必先 dry-run）

```powershell
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --dry-run
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --repeat 1 --return-to-start
```

轨迹就是普通 JSON：`relative: true` 表示相对起始姿态的增量 counts（换姿态也能安全复用），`false` 表示绝对 counts (0–4095)：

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

### 3. 生成并跑一条幅度更大的可复现随机轨迹

```powershell
.venv\Scripts\python.exe trajectories\generate_random.py --seed 20261231 --points 8 --segment-time 1.6
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --dry-run
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --repeat 1
# 若中途中断，可按关键点续跑：
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --from-waypoint 6 --to-waypoint 8
```

### 4. 本机 SmolVLA 推理（权重需自行下载）

```powershell
cd vla
# 按 vla/README.md 下载 smolvla_base 或 smolvla_so101_tray（各约 907 MB）
$env:HF_HUB_OFFLINE = "1"; $env:TRANSFORMERS_OFFLINE = "1"
.venv\Scripts\python.exe vla_infer.py --model models\smolvla_so101_tray --device cpu `
  --task "Pick up the object and put it in the tray" --execute 10 --max-step 15 --rate 30
```

`--execute 0`（默认）只推理、不下发任何动作；执行时每步都按 EEPROM 限位裁剪，并相对当前物理位置限速（30 Hz）。

### 5. 命令速查

| 命令 | 作用 |
|---|---|
| `so101.py find-port` | 找出 ID 1–6 全部应答的串口 |
| `so101.py status` | 查看位置、角度/百分比、扭矩、电压、温度、校准 |
| `so101.py start [--hold]` | 安全开扭矩；`--hold` 持续监测直到 Ctrl+C |
| `so101.py stop` | **急停**：全部轴关闭扭矩 |
| `so101.py move --joint <name> --deg/--pct/--raw <v>` | 单关节移动 |
| `so101.py trajectory --file <json> [--dry-run]` | 关键点轨迹回放 |
| `so101.py calibrate --id so101_arm` | 交互式校准（与 LeRobot 流程一致） |
| `so101.py export-calibration` / `load-calibration` | EEPROM ↔ JSON 双向同步 |
| `so101.py home` / `demo` / `snapshot` / `teleop` | 回中位 / 小幅演示 / 存快照 / 双臂遥操作 |

---

## 上电前请先看安全说明

- **第一次开扭矩时请用手扶住大臂**，并清空周围障碍。
- **重力下垂**：大臂靠近机械限位或 PID(16/0/32) 扭矩偏低时可能缓慢摆动；发现异常立即 `so101.py stop` 泄力，之后用更小增量（单关节 ≤150 counts）。
- **夹爪过载**：低于约 1650 counts（下限 1617）会触发 STS3215 过载位 `0x20`；**夹爪指令不要低于 1800 counts**，恢复方法见[实验记录](docs/EXPERIMENTS.md)。
- **不要同时开两个控制进程**：`so101.lock` 保证串口单进程独占。
- **供电**：仅 USB 供电实测 4.8–4.9 V，建议接外部电源以保证 1 Mbps 稳定通信。

---

## 目录结构

```
.
├── so101.py                   # 协议栈 + 命令行（控制/校准/轨迹/急停）
├── probe.py                   # 波特率与舵机 ID 扫描
├── vision.py, camera_probe.py # 纸张检测与摄像头工具
├── setup.ps1                  # Windows 一键建环境
├── start.bat / status.bat / stop.bat
├── calibration/so101_arm.json # 真机 EEPROM 导出的校准（LeRobot v0.6.0 格式）
├── trajectories/              # 固定 + 固定种子随机轨迹与生成器
├── ref/                       # LeRobot v0.6.0 协议表与从臂定义
├── vla/                       # SmolVLA 下载器、离线推理与安全执行
└── docs/EXPERIMENTS.md        # 完整实验日志、故障与根因
```

---

## 下一步

- 想跑 Ubuntu + 完整 LeRobot 录数据/训练？看 [JereoZero/so101-real](https://github.com/JereoZero/so101-real)，本仓库的 `calibration/so101_arm.json` 可直接复用。
- 想真正夹起纸巾？把摄像头固定在桌边俯拍作为 `top`，再加腕部相机以匹配训练视角；或采集约 50 条示范对 `smolvla_base` 做 action-expert 微调。
- 想提速 VLA？安装 CUDA 版 PyTorch：`uv pip install --reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128`。

## 许可与致谢

MIT — 见 [LICENSE](LICENSE)。基于 [huggingface/lerobot](https://github.com/huggingface/lerobot) 与 [JereoZero/so101-real](https://github.com/JereoZero/so101-real)；VLA 权重来自 [lerobot/smolvla_base](https://huggingface.co/lerobot/smolvla_base) 与 [digas99/smolvla_so101_tray_v1](https://huggingface.co/digas99/smolvla_so101_tray_v1)。
