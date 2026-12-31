# SO-101 本机 SmolVLA 推理（Windows / CPU 可跑）

> 想先让机械臂动起来？看根目录 [README.md](../README.md)（英文）或 [README_zh.md](../README_zh.md)（中文），基础控制只需要 `pyserial`。
> 本目录是进阶模块：在 Windows 本机离线加载 SmolVLA-450M，把视觉 + 语言指令变成 6 轴动作块，并经过限位/限速闸门安全地发给真机。

先跑 `--execute 0`（只推理、不下发动作），看到动作目标合理后再小步执行；急停始终用根目录的 `stop.bat`。

## 1. 本机环境
- GPU：NVIDIA GeForce RTX 5060 Laptop，8 GB 显存（CUDA 13.3 驱动）
- CPU：AMD Ryzen 9 8945HX（16 核 / 32 线程），31 GB 内存
- Python：3.12.15（venv 位于 `vla\.venv`）
- 依赖：`torch 2.15.0+cpu`、`torchvision 0.29.2`、`lerobot 0.7.1`、`transformers 5.22.2`、`opencv-python-headless`、`pyserial`
- 实测推理速度：450M 模型在 **CPU 上 1.5–1.8 秒 / 50 步动作块**（10 步 flow-matching 去噪）

## 2. 下载的模型
| 模型 | 权重 | 用途 | 来源 |
|---|---|---|---|
| `lerobot/smolvla_base` | 907 MB | 通用底座（需微调） | ModelScope `lerobot/smolvla_base` |
| `digas99/smolvla_so101_tray_v1` | 907 MB | SO-101 微调：从桌面拿起物体放托盘 | HuggingFace 经 `hf-mirror.com` 分块下载 |
| `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` 配置/tokenizer | 5 MB | VLM 主干配置与分词器 | ModelScope |

权重下载后保存在 `vla\models\` 下（约 1.8 GB，已加入 `.gitignore`，不随仓库分发）；依赖见 `vla\requirements.txt`。

### 离线/网络避坑
本机 HTTP 代理（`127.0.0.1:50745`）对 HuggingFace LFS 大文件长连接不稳定（502 / 20 MB 后 EOF），直连 HF CDN 也易超时。可用做法：
1. 小文件与 base 权重走 ModelScope：`https://www.modelscope.cn/api/v1/models/<repo>/repo?Revision=master&FilePath=<file>`；
2. 微调权重走 `hf-mirror.com` 的 302 签名 CDN，用 `download_hfmirror.py` 按 32 MB Range 分块 + 断点续传；
3. 打开 `HF_HUB_OFFLINE=1` 与 `TRANSFORMERS_OFFLINE=1`，并把两个模型 `config.json` 的 `vlm_model_name`、`load_vlm_weights` 及 `policy_preprocessor.json` 的 `tokenizer_name` 指向本地 `models\SmolVLM2-500M-Video-Instruct`。
   - 关键：`smolvla_base/model.safetensors` 已内嵌全部 490 个 VLM 主干张量，因此 `load_vlm_weights=false` 即可，**省去重复下载 2 GB 的 VLM 权重**。
   - 原始配置已备份为 `config.orig.json`、`policy_preprocessor.orig.json`。

## 3. 推理与安全执行
```powershell
cd vla
$env:HF_HUB_OFFLINE = "1"
$env:TRANSFORMERS_OFFLINE = "1"
.venv\Scripts\python.exe vla_infer.py --model models\smolvla_so101_tray --device cpu `
  --task "Pick up the object and put it in the tray"          # 纯推理，不下发动作
.venv\Scripts\python.exe vla_infer.py --model models\smolvla_so101_tray --device cpu `
  --task "Pick up the object and put it in the tray" --execute 10 --max-step 15 --rate 30
```
`vla_infer.py` 的安全约束：
- 每步目标裁剪到 EEPROM 限位，并相对当前物理位置限速 `--max-step`（默认 15 counts / 30 Hz）；
- 单次最多执行 `--execute` 步（默认 0 = 仅推理）；
- 输出保存至 `vla_last_actions.json`；`Ctrl+C` 可中断；急停仍用 `..\stop.bat`；串口可用 `--port COMx` 指定（默认 `COM3`）。

## 4. 本次实测结论
1. **底座模型 `smolvla_base`**：能正常加载并输出 `(50, 6)` 动作块，但前 5 轴目标全部收敛到 0° 附近、夹爪 9%，没有任何抓取语义 —— 符合官方「base model 必须微调」的说明，**不能直接下发真机**。
2. **SO-101 微调模型 `smolvla_so101_tray_v1`**：输出连续、方向一致的关节目标。分 4 次限速执行共 55 步后，夹爪指尖从距纸巾约 150 px 收敛到约 25 px（大臂 −84.7° → −14.8°，肘部 75.2° → 35.3°），随后温和合拢夹爪到 14.9%，**仍差最后一点，没有夹起纸巾**。
3. 未夹起的原因：该策略训练时依赖**固定俯视 top 相机 + 腕部 wrist 相机**双视角，而当前只有一个随臂移动的 USB 摄像头（脚本把同一画面分别喂给 top/wrist）；且训练物体是托盘任务中的硬质物件，不是薄纸巾。

## 5. 要真正夹起纸巾，下一步
1. 把 1 号 USB 摄像头**固定在桌边俯拍**（作为 top），再加/保留腕部相机作为 wrist，使相机布局与训练一致；
2. 或采集约 50 条「夹纸巾」示范数据，在本机对 `smolvla_base` 做 action-expert 微调（`train_expert_only=true`）；
3. 若启用 GPU：安装 CUDA 版 PyTorch（`uv pip install --reinstall torch torchvision --index-url https://download.pytorch.org/whl/cu128`），推理可从 ~1.6 s/块降到 ~0.2 s/块。
