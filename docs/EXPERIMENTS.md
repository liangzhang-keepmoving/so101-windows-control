# 实验记录：SO-101 真机启动、轨迹、急停、夹取与本机 VLA

> English summary: full lab log of real-hardware verification, trajectories, emergency stop, vision grasp attempts, and local SmolVLA inference — including failures, root causes and fixes. Section 5 documents the gripper overload recovery (`0x20`).

日期：2026-12-31。本文按时间顺序记录每次实际执行、观测结果、故障与修复，便于复现与排查。

---

## 1. 总线探测与真机启动

- `probe.py` 按波特率扫描 COM3，确认 `1,000,000 bps` 下 ID 1–6 全部应答；CH343 USB 转串口 VID=`1A86` / PID=`55D3` / SN=`5B42134302`。
- 总线电压 4.8–4.9 V，温度 26–29 °C；EEPROM 已有 homing_offset 与 Min/Max 限位。
- 寄存器地址对照 LeRobot v0.6.0 `tables.py` 实现（见 `ref/`）：符号幅值编码，`0xFFFF` 帧头，`(~sum(body)) & 0xFF` 校验。
- 初次启动直接写 `Torque_Enable/Lock` 且地址不准，导致状态异常；改为按 `tables.py` 地址配置，并**先写 `Goal_Position = Present_Position` 再开扭矩**，避免甩臂。
- 最终 `start` 结果：位置模式 + PID(16/0/32) + Return_Delay_Time=0，6 轴开扭矩保持原姿态无跳变；夹爪 7.6% → 25% → 7.6% 往返验证通过并复位。
- 校准导出至 `calibration/so101_arm.json`，并同步到 `%USERPROFILE%\.cache\huggingface\lerobot\calibration\robots\so_follower\so101_arm.json`。

---

## 2. 单关节移动与固定轨迹

- 大臂对应 `shoulder_lift`（ID 2），用 `so101.py move --joint shoulder_lift --raw 980 --step 10 --delay 0.04` 限速移动并回原位。
- 固定轨迹 `trajectories/big_arm_lift.json`、`demo_sequence.json`、`lower_arm.json` 使用关键点线性插值；`relative: true` 表示相对起始姿态的增量 counts，换姿态也能安全复用。
- 所有目标按 EEPROM 限位裁剪，并按 `--max-step`（默认 15 counts/周期）限速；`--dry-run` 只打印关键点不下发指令。

---

## 3. 摆动急停与通信健壮性

- 大臂接近行程下限时出现重力拉扯/摆动；用户要求立即停止后，`stop` 命令（及 `stop.bat`）下发全部轴 `Torque_Enable=0` 泄力，并提示先手托大臂再 `start`。
- 随机轨迹执行期间曾出现两个 Python 进程同时抢 COM3，导致指令交错；终止多余进程后加入 Windows 文件锁 `so101.lock`（单进程独占串口）。
- 1 Mbps 高频轮询偶发丢包，`read()` 返回 `None` 引发异常；加入读重试、上次有效值缓存、起始读取失败回退到限位中点，并降低速率、支持 `--from-waypoint / --to-waypoint` 分段续跑。

---

## 4. 幅度较大的随机轨迹

- `trajectories/generate_random.py --seed 20261231 --points 8 --segment-time 1.6` 生成 `random_walk.json`：
  - 以 `calibration/so101_arm.json` 限位为准，在 10%–90% 安全内缩区间采样；
  - 限制相邻关键点变化 ≤450 counts。
- 完整回放并稳定停住；中断后可用分段参数续跑。

---

## 5. 纸张 / 纸巾夹取尝试

- `camera_probe.py` 枚举摄像头并抓帧；`vision.py` 用 OpenCV 检测白色四边形，加入面积、亮度、凸性约束后排除天花板误判（`paper=None`）。
- 夹爪合到约 1650 counts（下限 1617）时触发 STS3215 过载保护，状态位 `0x20`。恢复方式：直接下发清保护位与放开扭矩，再重新开扭矩：
  ```python
  bus.ser.write(build_packet(6, WRITE, bytes([42]) + (2300).to_bytes(2, "little")))
  bus.ser.write(build_packet(6, WRITE, bytes([40, 0])))
  ```
  恢复后夹爪位置约 2137。**安全阈值：夹爪不要低于 1800 counts。**
- 夹取失败原因：1 号外接 USB 摄像头随臂体移动，夹爪在画面中的位置几乎不变，缺乏固定外部视角与手眼标定；薄纸巾贴桌面，物理对准难度大。

---

## 6. 本机 SmolVLA 安装、下载与推理

### 环境
- Python 3.12 venv，`torch 2.15.0+cpu`、`torchvision 0.29.2`、`lerobot 0.7.1`、`transformers 5.22.2`、`opencv-python-headless`。
- CPU 推理速度：450M 模型约 1.5–1.8 s / 50 步动作块（10 步 flow-matching 去噪）。
- 尝试安装 CUDA 版 `torch` 时 `uv pip install` 判定已满足（Checked 2 packages），实际仍为 CPU 版；需 `--reinstall` 才能切换。

### 模型与网络避坑
| 模型 | 大小 | 来源 |
|---|---|---|
| `lerobot/smolvla_base` | 907 MB | ModelScope 镜像 |
| `digas99/smolvla_so101_tray_v1` | 907 MB | `hf-mirror.com` 32 MB Range 分块下载 |
| `SmolVLM2-500M-Video-Instruct` 配置/tokenizer | 5 MB | ModelScope |

- 本机 HTTP 代理对 HuggingFace LFS 大文件不稳定（502 / 20 MB EOF）；改用 `hf-mirror.com` 302 签名 CDN + Range 分块断点续传（`vla/download_hfmirror.py`）。
- 离线配置：`HF_HUB_OFFLINE=1`、`TRANSFORMERS_OFFLINE=1`；`config.json` 设 `load_vlm_weights=false` + 本地 `vlm_model_name`；`policy_preprocessor.json` 设本地 `tokenizer_name`。`smolvla_base/model.safetensors` 已内含 490 个 VLM 主干张量，因此无需重复下载约 2 GB VLM 权重。
- 模型的 `config.json` / `policy_preprocessor.json` 中的本地路径指向下载目录，原始配置保留为 `*.orig.json`（这些文件不入库，按 `vla/README.md` 生成）。

### 推理结论
1. `smolvla_base`：能正常输出 `(50, 6)` 动作块，但前 5 轴收敛到 0° 附近、夹爪 9%，无抓取语义 —— 符合官方「base model 必须微调」的说明，不可直接下发真机。
2. `smolvla_so101_tray_v1`：输出连续合理。分 4 次限速执行共 55 步（大臂 −84.7° → −14.8°，肘部 75.2° → 35.3°），夹爪指尖与纸巾边缘的画面距离约 150 px → 25 px，随后合拢夹爪到 14.9%，**仍未夹起纸巾**。
3. 未夹起的根因：策略训练用固定俯视 `top` + 腕部 `wrist` 双相机，当前仅有一个随臂移动的 USB 摄像头（脚本把同一帧裁成三路喂入）；且训练目标是托盘硬物而非贴桌薄纸。

### 后续改进方向
- 固定俯视相机作为 `top`，另配腕部相机作为 `wrist`，使相机布局与训练一致；
- 或采集约 50 条“夹纸巾”示范数据，对 `smolvla_base` 做 action-expert 微调（`train_expert_only=true`）；
- 安装 CUDA 版 PyTorch 提速推理：`uv pip install --reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128`。
