#!/usr/bin/env python3
"""SO-101 (Feetech STS3215) Windows controller.

Protocol and control table are aligned with HuggingFace LeRobot v0.6.0:
  https://github.com/huggingface/lerobot/blob/v0.6.0/src/lerobot/motors/feetech/tables.py
  https://github.com/JereoZero/so101-real

Only pyserial is required. No Linux-only dependencies (dynamixel_sdk / torch / av).

Examples:
  python so101.py find-port
  python so101.py status
  python so101.py start
  python so101.py calibrate --id my_arm
  python so101.py move --joint gripper --pct 60
  python so101.py demo
  python so101.py teleop --leader COM4 --follower COM3
"""

from __future__ import annotations

import argparse
import json
import math
import msvcrt
import os
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

# ---------------------------------------------------------------------------
# Constants (LeRobot v0.6.0 / Feetech STS3215, protocol 0, 1_000_000 bps)
# ---------------------------------------------------------------------------
BAUDRATE = 1_000_000
MOTORS: list[tuple[str, int]] = [
    ("shoulder_pan", 1),
    ("shoulder_lift", 2),
    ("elbow_flex", 3),
    ("wrist_flex", 4),
    ("wrist_roll", 5),
    ("gripper", 6),
]
ID_TO_NAME = {mid: name for name, mid in MOTORS}
NAME_TO_ID = dict(MOTORS)
RESOLUTION = 4096
MAX_RES = RESOLUTION - 1  # 4095

# Control table: name -> (address, size_bytes)
REG = {
    "Firmware_Major_Version": (0, 1),
    "Firmware_Minor_Version": (1, 1),
    "Model_Number": (3, 2),
    "ID": (5, 1),
    "Baud_Rate": (6, 1),
    "Return_Delay_Time": (7, 1),
    "Min_Position_Limit": (9, 2),
    "Max_Position_Limit": (11, 2),
    "Max_Temperature_Limit": (13, 1),
    "Max_Torque_Limit": (16, 2),
    "Protection_Current": (28, 2),
    "Overload_Torque": (36, 1),
    "Homing_Offset": (31, 2),
    "Operating_Mode": (33, 1),
    "P_Coefficient": (21, 1),
    "I_Coefficient": (22, 1),
    "D_Coefficient": (23, 1),
    "Torque_Enable": (40, 1),
    "Acceleration": (41, 1),
    "Goal_Position": (42, 2),
    "Goal_Time": (44, 2),
    "Torque_Limit": (48, 2),
    "Lock": (55, 1),
    "Present_Position": (56, 2),
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
    "Status": (65, 1),
    "Moving": (66, 1),
}
# Sign-magnitude encoding bit index (LeRobot tables.py)
SIGN_MAGNITUDE_BITS = {
    "Present_Position": 15,
    "Goal_Position": 15,
    "Present_Velocity": 15,
    "Present_Load": 10,
    "Homing_Offset": 11,
}

PING = 0x01
READ = 0x02
WRITE = 0x03

HERE = Path(__file__).resolve().parent
CALIB_DIR = HERE / "calibration"
LEROBOT_CACHE = (
    Path(os.environ["USERPROFILE"])
    / ".cache"
    / "huggingface"
    / "lerobot"
    / "calibration"
    / "robots"
    / "so_follower"
)


# ---------------------------------------------------------------------------
# Sign-magnitude helpers (identical to LeRobot encoding_utils.py)
# ---------------------------------------------------------------------------
def decode_sign(value: int, sign_bit: int) -> int:
    direction = (value >> sign_bit) & 1
    magnitude = value & ((1 << sign_bit) - 1)
    return -magnitude if direction else magnitude


def encode_sign(value: int, sign_bit: int) -> int:
    max_magnitude = (1 << sign_bit) - 1
    if abs(value) > max_magnitude:
        raise ValueError(f"|{value}| exceeds sign-magnitude limit {max_magnitude}")
    return ((1 if value < 0 else 0) << sign_bit) | abs(value)


def checksum(data: bytes) -> int:
    return (~sum(data)) & 0xFF


def build_packet(motor_id: int, instruction: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    body = bytes([motor_id, length, instruction]) + params
    return b"\xff\xff" + body + bytes([checksum(body)])


def parse_response(buf: bytes) -> tuple[int, int, bytes] | None:
    """Return (id, error, data) or None if invalid/incomplete."""
    if len(buf) < 6 or buf[:2] != b"\xff\xff":
        return None
    length = buf[3]
    expected = 4 + length
    if len(buf) < expected:
        return None
    pkt = buf[:expected]
    if checksum(pkt[2:-1]) != pkt[-1]:
        return None
    return pkt[2], pkt[4], pkt[5:-1]


LOCK_FILE = HERE / "so101.lock"


class FeetechBus:
    """Minimal Feetech SCS protocol-0 bus over pyserial, with single-process lock."""

    def __init__(self, port: str, baudrate: int = BAUDRATE, timeout: float = 0.05):
        self._lock_fp = open(LOCK_FILE, "a+b")
        if self._lock_fp.seek(0, os.SEEK_END) == 0:
            self._lock_fp.write(b" ")
            self._lock_fp.flush()
        self._lock_fp.seek(0)
        try:
            msvcrt.locking(self._lock_fp.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            self._lock_fp.close()
            raise RuntimeError("另一个 so101.py 进程正在占用串口；请等待其结束或先执行 so101.py stop")
        self.port = port
        self._cache: dict[tuple[str, int], int] = {}
        try:
            self.ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
            self.ser.reset_input_buffer()
        except Exception:
            self.close()
            raise

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass
        try:
            self._lock_fp.seek(0)
            msvcrt.locking(self._lock_fp.fileno(), msvcrt.LK_UNLCK, 1)
            self._lock_fp.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _transact(self, motor_id: int, instruction: int, params: bytes = b"", retries: int = 4):
        packet = build_packet(motor_id, instruction, params)
        for _ in range(retries):
            self.ser.reset_input_buffer()
            self.ser.write(packet)
            self.ser.flush()
            deadline = time.monotonic() + 0.12
            while time.monotonic() < deadline:
                raw = self.ser.read(64)
                if not raw:
                    continue
                idx = raw.find(b"\xff\xff")
                while idx != -1:
                    parsed = parse_response(raw[idx:])
                    if parsed is not None:
                        return parsed
                    idx = raw.find(b"\xff\xff", idx + 1)
        return None

    def ping(self, motor_id: int) -> bool:
        return self._transact(motor_id, PING) is not None

    def scan(self, ids: list[int] | None = None) -> list[int]:
        ids = ids if ids is not None else list(range(0, 21))
        return [mid for mid in ids if self.ping(mid)]

    def read_raw(self, reg_name: str, motor_id: int) -> int | None:
        addr, size = REG[reg_name]
        resp = self._transact(motor_id, READ, bytes([addr, size]))
        if resp is None or resp[1] != 0:
            return None
        data = resp[2]
        if len(data) < size:
            return None
        return int.from_bytes(data[:size], "little")

    def read(self, reg_name: str, motor_id: int) -> int | None:
        val = self.read_raw(reg_name, motor_id)
        if val is None:  # one retry on transient packet loss
            val = self.read_raw(reg_name, motor_id)
        if val is None:  # fall back to last known good value to keep the control loop alive
            return self._cache.get((reg_name, motor_id))
        decoded = decode_sign(val, SIGN_MAGNITUDE_BITS[reg_name]) if reg_name in SIGN_MAGNITUDE_BITS else val
        self._cache[(reg_name, motor_id)] = decoded
        return decoded

    def write(self, reg_name: str, motor_id: int, value: int, retries: int = 3) -> bool:
        addr, size = REG[reg_name]
        if reg_name in SIGN_MAGNITUDE_BITS:
            value = encode_sign(value, SIGN_MAGNITUDE_BITS[reg_name])
        params = bytes([addr]) + (value & 0xFFFF).to_bytes(size, "little")
        for _ in range(retries):
            resp = self._transact(motor_id, WRITE, params)
            if resp is not None and resp[1] == 0:
                return True
        return False

    def disable_torque(self, ids: list[int] | None = None) -> None:
        for mid in ids or [m[1] for m in MOTORS]:
            self.write("Torque_Enable", mid, 0)
            self.write("Lock", mid, 0)

    def enable_torque(self, ids: list[int] | None = None) -> None:
        # Set goal to present position (clamped to EEPROM limits) so no sudden jump occurs.
        for mid in ids or [m[1] for m in MOTORS]:
            pos = self.read("Present_Position", mid)
            lo = self.read("Min_Position_Limit", mid)
            hi = self.read("Max_Position_Limit", mid)
            if pos is not None:
                if lo is not None and hi is not None and hi > lo:
                    pos = max(lo, min(hi, pos))
                self.write("Goal_Position", mid, pos)
            self.write("Torque_Enable", mid, 1)
            self.write("Lock", mid, 1)


# ---------------------------------------------------------------------------
# Discovery
# ---------------------------------------------------------------------------
def list_ports_with_serials() -> list[dict]:
    out = []
    for p in list_ports.comports():
        out.append(
            {
                "device": p.device,
                "description": p.description,
                "vid": p.vid,
                "pid": p.pid,
                "serial_number": p.serial_number,
                "hwid": p.hwid,
            }
        )
    return out


def find_arm_port(ids: list[int] | None = None, verbose: bool = False) -> tuple[str, list[int]]:
    """Prefer CH343/CH340 adapters (VID 1A86), then probe all COM ports."""
    ids = ids or [m[1] for m in MOTORS]
    ports = list_ports_with_serials()
    ordered = sorted(ports, key=lambda p: (0 if p["vid"] == 0x1A86 else 1, p["device"]))
    for p in ordered:
        try:
            with FeetechBus(p["device"]) as bus:
                found = bus.scan(ids)
        except Exception:
            continue
        if found == sorted(ids):
            if verbose:
                print(f"[find] {p['device']} ({p['description']}, SN={p['serial_number']}) -> IDs {found}")
            return p["device"], found
    raise RuntimeError("未找到包含 6 个 SO-101 舵机 (ID 1-6) 的串口，请检查 USB/供电或使用 find-port 排查")


# ---------------------------------------------------------------------------
# Calibration (LeRobot v0.6.0 JSON compatible)
# ---------------------------------------------------------------------------
def calibration_path(arm_id: str) -> Path:
    return CALIB_DIR / f"{arm_id}.json"


def lerobot_calibration_path(arm_id: str) -> Path:
    return LEROBOT_CACHE / f"{arm_id}.json"


def load_calibration(arm_id: str) -> dict | None:
    for path in (calibration_path(arm_id), lerobot_calibration_path(arm_id)):
        if path.exists():
            return json.loads(path.read_text(encoding="utf-8"))
    return None


def save_calibration(arm_id: str, cal: dict) -> list[Path]:
    CALIB_DIR.mkdir(parents=True, exist_ok=True)
    LEROBOT_CACHE.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(cal, indent=2, ensure_ascii=False)
    paths = [calibration_path(arm_id), lerobot_calibration_path(arm_id)]
    for path in paths:
        path.write_text(payload, encoding="utf-8")
    return paths


def read_eeprom_calibration(bus: FeetechBus) -> dict:
    cal = {}
    for name, mid in MOTORS:
        cal[name] = {
            "id": mid,
            "drive_mode": 0,
            "homing_offset": int(bus.read("Homing_Offset", mid) or 0),
            "range_min": int(bus.read("Min_Position_Limit", mid) or 0),
            "range_max": int(bus.read("Max_Position_Limit", mid) or 0),
        }
    return cal


def eeprom_matches_file(bus: FeetechBus, cal: dict) -> bool:
    eeprom = read_eeprom_calibration(bus)
    for name, _ in MOTORS:
        a, b = eeprom[name], cal[name]
        if a["homing_offset"] != b["homing_offset"] or a["range_min"] != b["range_min"] or a["range_max"] != b["range_max"]:
            return False
    return True


def write_eeprom_calibration(bus: FeetechBus, cal: dict) -> None:
    for name, mid in MOTORS:
        c = cal[name]
        bus.write("Homing_Offset", mid, int(c["homing_offset"]))
        bus.write("Min_Position_Limit", mid, int(c["range_min"]))
        bus.write("Max_Position_Limit", mid, int(c["range_max"]))
        time.sleep(0.005)


def to_normalized(name: str, raw_pos: int, cal: dict | None) -> str:
    if cal is None:
        return "N/A (未校准)"
    c = cal[name]
    if name == "gripper":
        span = c["range_max"] - c["range_min"]
        if span == 0:
            return "N/A"
        return f"{(raw_pos - c['range_min']) / span * 100:.1f}%"
    mid = (c["range_min"] + c["range_max"]) / 2
    return f"{(raw_pos - mid) * 360 / MAX_RES:.1f}deg"


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------
def cmd_find_port(args):
    print("COM 端口扫描结果 (SO-101 使用 VID=1A86 / PID=55D3, 1,000,000 bps):")
    for p in list_ports_with_serials():
        vid_pid = f"VID={p['vid']:04X} PID={p['pid']:04X}" if p["vid"] is not None else ""
        ids = []
        try:
            with FeetechBus(p["device"]) as bus:
                ids = bus.scan()
        except Exception:
            pass
        tag = " <== SO-101 (ID 1-6)" if ids == [1, 2, 3, 4, 5, 6] else (f" <== Feetech IDs {ids}" if ids else "")
        print(f"  {p['device']:6s} | {p['description']} | {vid_pid} | SN={p['serial_number']}{tag}")
    try:
        port, _ = find_arm_port()
        print(f"\n自动识别成功: {port}")
    except RuntimeError as e:
        print(f"\n{e}")


def print_status(bus: FeetechBus, port: str, arm_id: str):
    cal = load_calibration(arm_id)
    eeprom = read_eeprom_calibration(bus)
    eeprom_calibrated = all(c["range_max"] > c["range_min"] for c in eeprom.values())
    file_ok = cal is not None and eeprom_matches_file(bus, cal)
    print(f"\n=== SO-101 状态 | 串口={port} | id={arm_id} ===")
    print(f"校准文件: {'已找到且与舵机 EEPROM 一致' if file_ok else ('已找到但与 EEPROM 不一致' if cal else '未找到')}")
    print(f"舵机 EEPROM 限位: {'已写入' if eeprom_calibrated else '未校准（限位为 0）'}")
    print(f"{'关节':14s} {'ID':>2s} {'原始位置':>8s} {'归一化':>12s} {'目标':>6s} {'扭矩':>4s} {'电压':>6s} {'温度':>5s} {'homing':>7s} {'[min,max]':>14s}")
    for name, mid in MOTORS:
        pos = bus.read("Present_Position", mid)
        goal = bus.read("Goal_Position", mid)
        torque = bus.read("Torque_Enable", mid)
        volt = bus.read("Present_Voltage", mid)
        temp = bus.read("Present_Temperature", mid)
        e = eeprom[name]
        print(
            f"{name:14s} {mid:2d} {pos if pos is not None else -1:8d} "
            f"{to_normalized(name, pos or 0, eeprom if eeprom_calibrated else None):>12s} "
            f"{goal if goal is not None else -1:6d} {torque if torque is not None else -1:4d} "
            f"{(volt or 0) / 10:5.1f}V {temp if temp is not None else -1:4d}C "
            f"{e['homing_offset']:7d} [{e['range_min']},{e['range_max']}]"
        )
    print()


def cmd_status(args):
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        print_status(bus, port, args.id)


def configure_motors(bus: FeetechBus) -> None:
    """Same PID / mode setup as LeRobot SOFollower.connect()."""
    for name, mid in MOTORS:
        bus.write("Operating_Mode", mid, 0)  # position servo
        bus.write("Return_Delay_Time", mid, 0)
        bus.write("P_Coefficient", mid, 16)
        bus.write("I_Coefficient", mid, 0)
        bus.write("D_Coefficient", mid, 32)
        if name == "gripper":
            bus.write("Max_Torque_Limit", mid, 500)
            bus.write("Protection_Current", mid, 250)
            bus.write("Overload_Torque", mid, 25)
        time.sleep(0.003)


def cmd_start(args):
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        found = bus.scan([m[1] for m in MOTORS])
        if found != [m[1] for m in MOTORS]:
            raise RuntimeError(f"电机响应不完整: {found}，期望 [1, 2, 3, 4, 5, 6]")
        print(f"[1/5] 串口 {port} 已连接，6 个 STS3215 舵机全部应答")
        cal = load_calibration(args.id)
        if cal and not eeprom_matches_file(bus, cal):
            print("[2/5] 校准文件与舵机 EEPROM 不一致，正在写入 EEPROM ...")
            bus.disable_torque()
            write_eeprom_calibration(bus, cal)
        elif cal:
            print("[2/5] 校准参数已确认（文件与 EEPROM 一致）")
        else:
            print("[2/5] 未找到校准文件；使用舵机当前 EEPROM 参数，建议后续运行 calibrate")
        configure_motors(bus)
        print("[3/5] 位置模式 / PID / 加减速参数已配置")
        bus.enable_torque()
        print("[4/5] 扭矩已开启（保持当前姿态，无突然移动）")
        print_status(bus, port, args.id)
        print("[5/5] 启动完成。可用命令: status / move / demo / calibrate / teleop")
        if args.hold:
            print("持续监测中，按 Ctrl+C 退出（退出时自动关闭扭矩）...")
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                bus.disable_torque()
                print("\n已关闭扭矩并退出。")


def cmd_torque(args):
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        if args.state == "on":
            bus.enable_torque()
            print("扭矩已开启（保持当前姿态）")
        else:
            bus.disable_torque()
            print("扭矩已关闭（可手动拖动机械臂）")


def cmd_calibrate(args):
    """Interactive LeRobot-style two-stage calibration."""
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        print("=== SO-101 校准（与 LeRobot v0.6.0 流程一致）===")
        print("注意：校准前请移开周边障碍物，确保机械臂可自由活动。")
        bus.disable_torque()
        input("\n步骤 1/3：把机械臂摆到各关节行程的中间位置，然后按 ENTER ...")
        positions = {name: bus.read("Present_Position", mid) for name, mid in MOTORS}
        if any(v is None for v in positions.values()):
            raise RuntimeError("读取关节位置失败，请检查供电和 USB 线")
        homing_offsets = {name: int(pos - int(MAX_RES / 2)) for name, pos in positions.items()}
        print("已记录 homing offsets:", homing_offsets)

        range_mins = dict(positions)
        range_maxes = dict(positions)
        print("\n步骤 2/3：依次缓慢手动转动每个关节到最小和最大限位（含 wrist_roll 与 gripper），")
        print("          程序会持续记录范围；走完所有关节后按 ENTER 停止采样 ...")
        try:
            input("          按 ENTER 开始采样并等待你移动关节 ...")
        except EOFError:
            pass
        print("          采样中（每秒刷新一次），完成后按 Ctrl+C 结束采样 ...")
        samples = 0
        try:
            while True:
                time.sleep(0.02)
                for name, mid in MOTORS:
                    pos = bus.read("Present_Position", mid)
                    if pos is None:
                        continue
                    range_mins[name] = min(range_mins[name], pos)
                    range_maxes[name] = max(range_maxes[name], pos)
                samples += 1
                if samples % 50 == 0:
                    print(f"          采样 {samples} 次 | "
                          + " ".join(f"{n[:4]}:{range_mins[n]}~{range_maxes[n]}" for n, _ in MOTORS))
        except KeyboardInterrupt:
            pass
        print("\n步骤 3/3：写入校准参数 ...")
        cal = {}
        for name, mid in MOTORS:
            rmin, rmax = range_mins[name], range_maxes[name]
            if name == "wrist_roll" and rmax - rmin < 100:  # 360 度关节未走过完整行程
                rmin, rmax = 0, MAX_RES
            cal[name] = {
                "id": mid,
                "drive_mode": 0,
                "homing_offset": homing_offsets[name],
                "range_min": rmin,
                "range_max": rmax,
            }
        write_eeprom_calibration(bus, cal)
        paths = save_calibration(args.id, cal)
        print("校准完成，已保存至：")
        for p in paths:
            print("  ", p)
        print(json.dumps(cal, indent=2))


def cmd_export_calibration(args):
    """Export the calibration currently stored in motor EEPROM to a LeRobot-compatible JSON."""
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        cal = read_eeprom_calibration(bus)
    paths = save_calibration(args.id, cal)
    print("已从 EEPROM 导出校准参数并保存至:")
    for p in paths:
        print("  ", p)
    print(json.dumps(cal, indent=2))


def cmd_load_calibration(args):
    path = Path(args.file) if args.file else calibration_path(args.id)
    if not path.exists():
        raise FileNotFoundError(path)
    cal = json.loads(path.read_text(encoding="utf-8"))
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        bus.disable_torque()
        write_eeprom_calibration(bus, cal)
        saved = save_calibration(args.id, cal)
        print("已写入 EEPROM:", path)
        print("同步至:", *saved, sep="\n  ")


def cmd_move(args):
    port = args.port or find_arm_port()[0]
    if args.joint not in NAME_TO_ID:
        raise ValueError(f"未知关节 {args.joint}，可选: {', '.join(n for n, _ in MOTORS)}")
    mid = NAME_TO_ID[args.joint]
    cal = load_calibration(args.id)
    with FeetechBus(port) as bus:
        cur = bus.read("Present_Position", mid)
        if args.raw is not None:
            target = args.raw
        elif args.deg is not None:
            if cal is None:
                raise RuntimeError("度模式需要校准文件，请先运行 calibrate 或使用 --raw")
            c = cal[args.joint]
            mid_pos = (c["range_min"] + c["range_max"]) / 2
            target = int(args.deg * MAX_RES / 360 + mid_pos)
        elif args.pct is not None:
            if cal is None:
                raise RuntimeError("百分比模式需要校准文件，请先运行 calibrate 或使用 --raw")
            c = cal[args.joint]
            target = int(args.pct / 100 * (c["range_max"] - c["range_min"]) + c["range_min"])
        else:
            raise ValueError("请指定 --raw / --deg / --pct 之一")
        if cal is not None:
            c = cal[args.joint]
            target = max(c["range_min"], min(c["range_max"], target))
        else:
            target = max(0, min(MAX_RES, target))
        bus.enable_torque([mid])
        print(f"{args.joint} (ID {mid}): {cur} -> {target}")
        if args.step == 0:
            bus.write("Goal_Position", mid, target)
        else:
            step = args.step
            while True:
                pos = bus.read("Present_Position", mid)
                diff = target - pos
                if abs(diff) <= step:
                    bus.write("Goal_Position", mid, target)
                    break
                bus.write("Goal_Position", mid, int(pos + (step if diff > 0 else -step)))
                time.sleep(args.delay)
        time.sleep(0.25)
        print("当前位置:", bus.read("Present_Position", mid))


def cmd_home(args):
    port = args.port or find_arm_port()[0]
    cal = load_calibration(args.id)
    if cal is None:
        raise RuntimeError("需要校准文件才能回中位，请先运行 calibrate")
    with FeetechBus(port) as bus:
        bus.enable_torque()
        targets = {mid: int((cal[name]["range_min"] + cal[name]["range_max"]) / 2) for name, mid in MOTORS}
        print("回到中位:", {ID_TO_NAME[k]: v for k, v in targets.items()})
        for _ in range(60):
            done = True
            for mid, target in targets.items():
                pos = bus.read("Present_Position", mid)
                if abs(pos - target) > 5:
                    diff = target - pos
                    bus.write("Goal_Position", mid, int(pos + max(-20, min(20, diff))))
                    done = False
            if done:
                break
            time.sleep(0.03)
        print("当前位置:", {name: bus.read("Present_Position", mid) for name, mid in MOTORS})


def cmd_demo(args):
    """Gentle demo around the current pose; Ctrl+C stops & releases torque."""
    port = args.port or find_arm_port()[0]
    cal = load_calibration(args.id)
    with FeetechBus(port) as bus:
        base = {mid: bus.read("Present_Position", mid) for _, mid in MOTORS}
        bus.enable_torque()
        amp = args.amplitude
        print(f"演示中（幅度 ±{amp} counts），按 Ctrl+C 立即停止并关闭扭矩 ...")
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < args.duration:
                phase = (time.monotonic() - t0) * 2 * 3.14159 / args.period
                wave = int(amp * (0.5 - 0.5 * math.cos(phase)))
                for idx, (name, mid) in enumerate(MOTORS):
                    offset = wave if idx % 2 == 0 else -wave
                    target = base[mid] + offset
                    if cal is not None:
                        c = cal[name]
                        target = max(c["range_min"], min(c["range_max"], target))
                    else:
                        target = max(0, min(MAX_RES, target))
                    bus.write("Goal_Position", mid, int(target))
                time.sleep(0.03)
        except KeyboardInterrupt:
            print("\n用户中断")
        finally:
            bus.disable_torque()
            print("演示结束，扭矩已关闭。")


def cmd_teleop(args):
    """Mirror leader arm to follower arm (requires two USB-serial arms)."""
    leader_port = args.leader
    follower_port = args.follower
    print(f"Leader={leader_port} -> Follower={follower_port} | Ctrl+C 结束并关闭从臂扭矩")
    with FeetechBus(leader_port) as leader, FeetechBus(follower_port) as follower:
        if leader.scan([m[1] for m in MOTORS]) != [m[1] for m in MOTORS]:
            raise RuntimeError("主臂电机不完整")
        if follower.scan([m[1] for m in MOTORS]) != [m[1] for m in MOTORS]:
            raise RuntimeError("从臂电机不完整")
        follower.enable_torque()
        rate = args.rate
        try:
            while True:
                for _, mid in MOTORS:
                    pos = leader.read("Present_Position", mid)
                    if pos is not None:
                        follower.write("Goal_Position", mid, pos)
                time.sleep(1.0 / rate)
        except KeyboardInterrupt:
            print("\n结束遥操作")
        finally:
            follower.disable_torque()
            print("从臂扭矩已关闭。")


def cmd_trajectory(args):
    """Replay a fixed trajectory from JSON with linear interpolation and safety limits."""
    path = Path(args.file)
    if not path.exists():
        raise FileNotFoundError(path)
    spec = json.loads(path.read_text(encoding="utf-8"))
    waypoints = spec.get("waypoints")
    if not isinstance(waypoints, list) or not waypoints:
        raise ValueError("轨迹文件必须包含非空 'waypoints' 列表")
    relative = bool(spec.get("relative", True))
    segment_time = float(args.segment_time or spec.get("segment_time_s", 1.5))
    rate = float(args.rate)
    max_step = int(args.max_step)
    repeats = int(args.repeat)

    for i, wp in enumerate(waypoints):
        unknown = set(wp) - set(NAME_TO_ID)
        if unknown:
            raise ValueError(f"关键点 {i} 含未知关节: {unknown}")

    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        limits = {}
        for name, mid in MOTORS:
            lo = bus.read("Min_Position_Limit", mid)
            hi = bus.read("Max_Position_Limit", mid)
            limits[name] = (lo, hi) if (lo is not None and hi is not None and hi > lo) else (0, MAX_RES)
        start = {}
        for name, mid in MOTORS:
            pos = bus.read("Present_Position", mid)
            if pos is None:
                lo, hi = limits[name]
                pos = int((lo + hi) / 2)
                print(f"  警告: {name} 起始位置读取失败，暂用限位中点 {pos}")
            start[name] = pos

        def clamp(name: str, v: int) -> int:
            lo, hi = limits[name]
            return max(lo, min(hi, int(v)))

        # Resolve waypoints into absolute target positions (always include start as p0).
        points = [dict(start)]
        for wp in waypoints:
            target = dict(points[-1])
            for name, delta in wp.items():
                target[name] = start[name] + float(delta) if relative else float(delta)
            points.append({name: clamp(name, v) for name, v in target.items()})
        # Ensure trajectory returns to start unless the last waypoint explicitly differs.
        if args.return_to_start and points[-1] != points[0]:
            points.append(dict(points[0]))
        # Optional slice: run only P[from] -> ... -> P[to], starting from current pose.
        from_idx = args.from_waypoint if args.from_waypoint is not None else 0
        to_idx = args.to_waypoint if args.to_waypoint is not None else len(points) - 1
        if not (0 <= from_idx < to_idx <= len(points) - 1):
            raise ValueError(f"切片范围无效: from={from_idx}, to={to_idx}, 总点数={len(points)}")
        points = [dict(start)] + points[from_idx : to_idx + 1]

        print(f"轨迹: {path.name} | 模式={'相对' if relative else '绝对'} | 段时长={segment_time:.2f}s "
              f"| 重复={repeats} | 切片=P{from_idx}..P{to_idx}")
        for i, p in enumerate(points):
            print(f"  P{i}: " + " ".join(f"{n}={p[n]}" for n, _ in MOTORS))
        if args.dry_run:
            print("dry-run：未下发任何指令")
            return

        bus.enable_torque()
        interval = 1.0 / rate
        try:
            for rep in range(repeats):
                for seg in range(len(points) - 1):
                    p0, p1 = points[seg], points[seg + 1]
                    steps = max(1, int(round(segment_time * rate)))
                    for s in range(1, steps + 1):
                        ratio = s / steps
                        for name, mid in MOTORS:
                            desired = p0[name] + (p1[name] - p0[name]) * ratio
                            cur = bus.read("Present_Position", mid)
                            target = clamp(name, int(desired))
                            # Slew-rate limit relative to current physical position
                            if cur is not None:
                                target = max(cur - max_step, min(cur + max_step, target))
                            bus.write("Goal_Position", mid, target)
                        time.sleep(interval)
                print(f"  第 {rep + 1}/{repeats} 轮完成")
        except KeyboardInterrupt:
            print("\n用户中断轨迹")
        finally:
            if args.release:
                bus.disable_torque()
                print("轨迹结束，扭矩已关闭")
            else:
                print("轨迹结束，保持当前姿态（torque off 可放手）")


def cmd_snapshot(args):
    port = args.port or find_arm_port()[0]
    with FeetechBus(port) as bus:
        snap = {name: bus.read("Present_Position", mid) for name, mid in MOTORS}
    out = Path(args.output)
    out.write_text(json.dumps(snap, indent=2), encoding="utf-8")
    print("已保存姿态快照:", out, snap)


def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default=None, help="COM 口，例如 COM3；省略时自动识别")
    common.add_argument("--id", default="so101_arm", help="机械臂 ID，用于校准文件命名")

    sub_common = argparse.ArgumentParser(add_help=False)
    sub_common.add_argument("--port", default=argparse.SUPPRESS)
    sub_common.add_argument("--id", default=argparse.SUPPRESS)

    p = argparse.ArgumentParser(description="SO-101 Windows 控制器 (LeRobot v0.6.0 协议兼容)", parents=[common])
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("find-port", parents=[sub_common], help="列出所有串口并识别 SO-101").set_defaults(func=cmd_find_port)
    sub.add_parser("status", parents=[sub_common], help="读取 6 个关节的实时状态").set_defaults(func=cmd_status)
    st = sub.add_parser("start", parents=[sub_common], help="启动机械臂（推荐入口）")
    st.add_argument("--hold", action="store_true", help="启动后保持进程并持续监测")
    st.set_defaults(func=cmd_start)
    tq = sub.add_parser("torque", parents=[sub_common], help="开启/关闭扭矩")
    tq.add_argument("state", choices=["on", "off"])
    tq.set_defaults(func=cmd_torque)
    stp = sub.add_parser("stop", parents=[sub_common], help="急停：立即关闭全部扭矩")
    stp.set_defaults(func=lambda a: (cmd_torque(argparse.Namespace(port=a.port, id=a.id, state="off")), print("急停完成，机械臂已泄力，可手动拖动。")))
    cal = sub.add_parser("calibrate", parents=[sub_common], help="交互式校准（写 EEPROM + 保存 LeRobot 格式 JSON）")
    cal.set_defaults(func=cmd_calibrate)
    ec = sub.add_parser("export-calibration", parents=[sub_common], help="从舵机 EEPROM 导出校准 JSON")
    ec.set_defaults(func=cmd_export_calibration)
    lc = sub.add_parser("load-calibration", parents=[sub_common], help="从 JSON 恢复校准到 EEPROM")
    lc.add_argument("--file", default=None)
    lc.set_defaults(func=cmd_load_calibration)
    mv = sub.add_parser("move", parents=[sub_common], help="移动单个关节")
    mv.add_argument("--joint", required=True, choices=[n for n, _ in MOTORS])
    g = mv.add_mutually_exclusive_group(required=True)
    g.add_argument("--raw", type=int, help="原始 counts (0-4095)")
    g.add_argument("--deg", type=float, help="相对中位的角度")
    g.add_argument("--pct", type=float, help="行程百分比 (0-100)")
    mv.add_argument("--step", type=int, default=20, help="每步最大 counts，0 表示直接下发")
    mv.add_argument("--delay", type=float, default=0.02)
    mv.set_defaults(func=cmd_move)
    sub.add_parser("home", parents=[sub_common], help="回到校准中位").set_defaults(func=cmd_home)
    dm = sub.add_parser("demo", parents=[sub_common], help="轻量往复演示（Ctrl+C 急停）")
    dm.add_argument("--amplitude", type=int, default=40)
    dm.add_argument("--period", type=float, default=3.0)
    dm.add_argument("--duration", type=float, default=12.0)
    dm.set_defaults(func=cmd_demo)
    tp = sub.add_parser("teleop", parents=[sub_common], help="双臂遥操作（主臂跟随到从臂）")
    tp.add_argument("--leader", required=True)
    tp.add_argument("--follower", required=True)
    tp.add_argument("--rate", type=float, default=50.0)
    tp.set_defaults(func=cmd_teleop)
    sn = sub.add_parser("snapshot", parents=[sub_common], help="保存当前姿态到 JSON")
    sn.add_argument("--output", default=str(HERE / "snapshot.json"))
    sn.set_defaults(func=cmd_snapshot)
    tr = sub.add_parser("trajectory", parents=[sub_common], help="回放固定轨迹（JSON 关键点插值）")
    tr.add_argument("--file", required=True, help="轨迹 JSON 文件路径")
    tr.add_argument("--repeat", type=int, default=1, help="重复轮数")
    tr.add_argument("--segment-time", type=float, default=None, help="覆盖每段时长（秒）")
    tr.add_argument("--rate", type=float, default=50.0, help="指令下发频率 Hz")
    tr.add_argument("--max-step", type=int, default=15, help="每周期单关节最大变化 counts")
    tr.add_argument("--return-to-start", action="store_true", help="结束后自动回到起始姿态")
    tr.add_argument("--from-waypoint", type=int, default=None, help="从关键点 P<n> 开始（用于分段执行）")
    tr.add_argument("--to-waypoint", type=int, default=None, help="执行到关键点 P<n> 结束（用于分段执行）")
    tr.add_argument("--release", action="store_true", help="结束后关闭扭矩")
    tr.add_argument("--dry-run", action="store_true", help="仅打印关键点，不下发指令")
    tr.set_defaults(func=cmd_trajectory)
    return p


def main():
    parser = build_parser()
    args = parser.parse_args()
    try:
        args.func(args)
    except Exception as e:
        print(f"[ERROR] {type(e).__name__}: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
