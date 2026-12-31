# SO-101 Windows 真机控制与本机 VLA 复现

> 参考仓库：[JereoZero/so101-real](https://github.com/JereoZero/so101-real)（LeRobot v0.6.0 + 幻尔 SO-101）
>
> 本项目把 SO-101 机械臂在 **Windows 上的真机启动、校准导出、单关节与固定/随机轨迹、急停、视觉纸张检测、以及本机 SmolVLA 模型下载与安全推理** 整理为一套可复现工程。
> 底层直接实现 Feetech STS3215（SCS 协议 0）串口通信，寄存器表、符号幅值编码、校准 JSON 与角度归一化公式均与 LeRobot v0.6.0 一致；基础控制仅依赖 `pyserial`，不需要 Ubuntu/conda/CUDA。

---

## 任务总览与实测结果

| # | 任务 | 实现位置 | 实测结果 |
|---|---|---|---|
| 1 | 启动 SO-101 并导出校准 | `so101.py`、`setup.ps1`、`calibration/so101_arm.json` | COM3 / 1,000,000 bps / ID 1–6 全部应答；6 轴开扭矩保持原姿态无跳变；夹爪 7.6% → 25% → 7.6% 往返通过 |
| 2 | 让大臂动一下 / 跑固定轨迹 | `so101.py move`、`trajectories/*.json` | `shoulder_lift` 限速单步移动；`big_arm_lift.json`、`demo_sequence.json`、`lower_arm.json` 关键点线性插值回放 |
| 3 | 摆动时立即停止 | `so101.py stop`、`stop.bat` | 立即下发全部轴 `Torque_Enable=0` 泄力；加入单进程串口锁、读取重试、限位裁剪与限速 |
| 4 | 幅度更大的随机轨迹 | `trajectories/generate_random.py`、`random_walk.json` | 固定种子 `20261231`，8 个关键点，安全区 10%–90%，相邻变化 ≤450 counts；完整跑完并稳定停住 |
| 5 | 纸张 / 纸巾夹取尝试 | `vision.py`、`camera_probe.py` | 单目四边形检测（面积/亮度/凸性约束）定位纸张；夹取未成功（见「已知限制」） |
| 6 | 本机安装 VLA 模型并推理 | `vla/` | `smolvla_base` + `smolvla_so101_tray` 各 907 MB 离线可用；微调模型输出连续动作并限速下发 55 步，未夹起薄纸巾 |

详细实验记录（含故障与根因分析）见 [`docs/EXPERIMENTS.md`](docs/EXPERIMENTS.md)。

---

## 硬件与实测环境（2026-12-31）

| 项目 | 实测值 |
|---|---|
| 串口 | `COM3` — `USB-Enhanced-SERIAL CH343`，VID=`1A86`，PID=`55D3`，SN=`5B42134302` |
| 总线 | Feetech STS3215 × 6，协议 0，1,000,000 bps |
| 关节映射 | `1=shoulder_pan`、`2=shoulder_lift`、`3=elbow_flex`、`4=wrist_flex`、`5=wrist_roll`、`6=gripper` |
| 供电 / 温度 | 总线读数 4.8–4.9 V，26–29 °C（偏低，建议接外部电源适配器） |
| 校准 | 舵机 EEPROM 已有 homing_offset 与 Min/Max 限位，已导出为 LeRobot v0.6.0 兼容 JSON |
| 上位机 | Windows，Python 3.12/3.13，NVIDIA RTX 5060 Laptop 8 GB（VLA 当前以 CPU 推理） |

> 目前只接入 1 条机械臂；双臂遥操作需再接第二条臂的 USB 串口。

---

## 目录结构

```
.
├── README.md                    # 本文件：任务总览与复现指南
├── docs/EXPERIMENTS.md          # 完整实验记录、故障与根因
├── so101.py                     # 主控制器：协议栈 / 启动 / 校准 / 移动 / 轨迹 / 急停
├── probe.py                     # 按波特率扫描电机 ID 的底层诊断
├── vision.py                    # 白色四边形（纸张）检测
├── camera_probe.py              # 摄像头枚举与抓帧
├── requirements.txt             # pyserial==3.5
├── setup.ps1                    # 一键创建 venv、装依赖、扫描端口
├── start.bat / status.bat / stop.bat   # 常用入口（stop.bat 一键急停）
├── calibration/so101_arm.json   # 从 EEPROM 导出的 LeRobot 兼容校准
├── trajectories/                # 固定/随机轨迹与生成器
│   ├── big_arm_lift.json / demo_sequence.json / lower_arm.json / random_walk.json
│   └── generate_random.py
├── ref/                         # LeRobot v0.6.0 与参考仓库的协议/配置源文件
└── vla/                         # SmolVLA 本机下载、离线推理与安全执行
    ├── README.md                # VLA 安装、避坑与复现命令
    ├── vla_infer.py             # 抓帧 / 构造 batch / 推理 / 限速下发
    ├── download_model.py / download_hfmirror.py   # 分块断点续传下载器
    └── requirements.txt
```

> 模型权重（约 1.8 GB）、Python 虚拟环境、运行日志和桌面抓帧均不入库，按下面步骤自行下载/生成。

---

## 从零复现

### 1. 硬件连接
1. 用 USB 数据线连接机械臂控制器（不要用只能充电的线）。
2. 接上**外部电源适配器**并上电；实测仅 USB 供电时总线电压 4.8–4.9 V，容易抖动或丢包。
3. 在「设备管理器 → 端口 (COM 和 LPT)」确认 `USB-Enhanced-SERIAL CH343 (COMx)`；如无，安装 WCH CH343 驱动。

### 2. 建立 Python 环境
```powershell
.\setup.ps1
```
脚本会创建 `.venv`、安装 `pyserial` 并扫描端口。可用 `$env:SO101_PYTHON` / `$env:SO101_UV` 覆盖 python / uv 路径。

### 3. 扫描端口与电机
```powershell
.venv\Scripts\python.exe so101.py find-port
.venv\Scripts\python.exe so101.py status
```
默认自动寻找 ID 1–6 全应答的串口；也可在所有命令后加 `--port COMx`。

### 4. 校准（首次或舵机重置后）
```powershell
# 若 EEPROM 已有出厂校准：直接导出并与本地 JSON 核对
.venv\Scripts\python.exe so101.py export-calibration

# 全新/重置过的舵机才需要交互式重新校准
.venv\Scripts\python.exe so101.py calibrate --id so101_arm
```
导出的 JSON 也会同步到 `%USERPROFILE%\.cache\huggingface\lerobot\calibration\robots\so_follower\so101_arm.json`，后续安装 LeRobot 可直接复用。

### 5. 启动
```powershell
.venv\Scripts\python.exe so101.py start      # 或直接双击 start.bat
```
启动流程：Ping 1–6 → 核对校准 → 位置模式 + PID(16/0/32) + 夹爪保护 → **先把 Goal_Position 对齐当前 Present_Position 再开扭矩**（避免甩臂）→ 打印状态。加 `--hold` 可持续监测，Ctrl+C 自动泄力。

### 6. 急停（任何时候）
```powershell
.venv\Scripts\python.exe so101.py stop       # 或双击 stop.bat
```
立即关闭全部轴扭矩。

---

## 任务复现命令

### 大臂动一下（单关节限速移动）
```powershell
.venv\Scripts\python.exe so101.py start
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 980 --step 10 --delay 0.04
.venv\Scripts\python.exe so101.py move --joint shoulder_lift --raw 860 --step 10 --delay 0.04
```
`--step 10 --delay 0.04` 表示每 40 ms 最多变化 10 counts；也可用 `--deg 10`（相对中位角度）或 `--pct 50`。

### 固定轨迹
```powershell
# 先 dry-run 看关键点，不下发任何指令
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --dry-run
# 确认无误再回放
.venv\Scripts\python.exe so101.py trajectory --file trajectories\big_arm_lift.json --repeat 1 --return-to-start
```
轨迹 JSON 格式：`relative: true` 表示相对起始姿态的增量 counts，`false` 表示绝对 counts (0–4095)。所有目标按 EEPROM 限位裁剪并限速（默认 `--max-step 15`）。

### 幅度较大的随机轨迹
```powershell
.venv\Scripts\python.exe trajectories\generate_random.py --seed 20261231 --points 8 --segment-time 1.6
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --dry-run
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --repeat 1
# 若中途中断，可按关键点分段续跑
.venv\Scripts\python.exe so101.py trajectory --file trajectories\random_walk.json --from-waypoint 6 --to-waypoint 8 --segment-time 0.7 --rate 40
```

### 视觉纸张检测
```powershell
.venv\Scripts\python.exe camera_probe.py --camera 1 --output camera_frames\frame.png
.venv\Scripts\python.exe vision.py --image camera_frames\frame.png
```

### 本机 SmolVLA 推理（详见 `vla/README.md`）
```powershell
cd vla
# 先按 vla/README.md 下载权重（模型不随仓库分发）
$env:HF_HUB_OFFLINE = "1"; $env:TRANSFORMERS_OFFLINE = "1"
.venv\Scripts\python.exe vla_infer.py --model models\smolvla_so101_tray --device cpu `
  --task "Pick up the object and put it in the tray" --execute 10 --max-step 15 --rate 30
```
默认 `--execute 0` 只推理不下发；执行时每步限位裁剪 + 相对物理位置限速，急停仍用 `..\stop.bat`。

---

## 安全要点

- **开扭矩前对齐目标位置**，防止突然甩臂；启动前确认周围无障碍物，并建议手扶大臂。
- **重力下垂**：大臂接近机械限位或 PID(16/0/32) 扭矩偏低时可能缓慢摆动；发现异常立即 `stop` 泄力，再规划增量 ≤150 counts 的小幅轨迹。
- **夹爪过载保护**：合到 1650 counts 附近（下限 1617）会触发 STS3215 过载位 `0x20`；**不要把夹爪指令低于 1800 counts**。清保护位方式见 `docs/EXPERIMENTS.md`。
- **单进程串口锁** `so101.lock` 防止两个进程抢 COM3；1 Mbps 高频轮询偶发丢包已通过读取重试 + 上次有效值缓存缓解。

---

## 已知限制与下一步

1. **夹取纸巾未成功**：训练策略依赖固定俯视 `top` + 腕部 `wrist` 双视角，当前只有随臂移动的单个 USB 摄像头（脚本把同一画面裁成三路喂入），且训练目标为托盘硬物而非贴桌薄纸。
   - 改进：把摄像头固定在桌边俯拍作为 top，另配腕部相机；或采集约 50 条夹纸巾示范对 `smolvla_base` 做 action-expert 微调。
2. **VLA 当前为 CPU 推理**（`torch 2.15.0+cpu`，约 1.5–1.8 s / 50 步动作块）。若启用 GPU：`uv pip install --reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128`。
3. 双臂遥操作需接入第二条臂；完整 LeRobot 录数据/训练建议在 Ubuntu 22.04 + NVIDIA GPU 环境进行，本仓库导出的校准文件可直接复用。

---

## 参考与致谢

- [JereoZero/so101-real](https://github.com/JereoZero/so101-real) — 硬件与软件复现参考
- [huggingface/lerobot](https://github.com/huggingface/lerobot) — v0.6.0 协议表 / 校准格式、v0.7.1 SmolVLA
- [lerobot/smolvla_base](https://huggingface.co/lerobot/smolvla_base)、[digas99/smolvla_so101_tray_v1](https://huggingface.co/digas99/smolvla_so101_tray_v1)

MIT License，详见 [LICENSE](LICENSE)。
