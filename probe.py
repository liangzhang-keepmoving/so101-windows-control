"""Probe Feetech STS3215 motors on a Windows COM port (SO-101 arm)."""
import sys
import time
import serial
from serial.tools import list_ports

PING = 0x01
READ = 0x02
WRITE = 0x03


def def_checksum(packet_body: bytes) -> int:
    return (~sum(packet_body)) & 0xFF


def make_packet(motor_id: int, instruction: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    body = bytes([motor_id, length, instruction]) + params
    return b"\xff\xff" + body + bytes([def_checksum(body)])


def read_response(ser: serial.Serial, timeout: float = 0.05):
    # find header
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        buf += b
        if len(buf) >= 2 and buf[-2:] == b"\xff\xff":
            buf = b"\xff\xff"
            continue
        if len(buf) >= 2 and buf[:2] == b"\xff\xff":
            if len(buf) >= 4:
                length = buf[3]
                expected = 4 + length
                if len(buf) >= expected:
                    pkt = buf[:expected]
                    chk = def_checksum(pkt[2:-1])
                    if chk == pkt[-1]:
                        return pkt
                    else:
                        return None
    return None


def ping(ser, motor_id):
    ser.reset_input_buffer()
    ser.write(make_packet(motor_id, PING))
    return read_response(ser)


def main():
    ports = list(list_ports.comports())
    print("Available ports:")
    for p in ports:
        print(f"  {p.device} | {p.description} | VID={p.vid} PID={p.pid} SN={p.serial_number}")

    target = sys.argv[1] if len(sys.argv) > 1 else (ports[0].device if ports else None)
    if not target:
        print("No COM port found")
        return

    for baud in (1000000, 115200, 57600, 9600):
        print(f"\n--- Trying baudrate {baud} on {target} ---")
        try:
            ser = serial.Serial(target, baudrate=baud, timeout=0.02)
        except Exception as e:
            print("  open failed:", e)
            continue
        found = []
        for mid in range(0, 21):
            resp = ping(ser, mid)
            if resp is not None:
                found.append((mid, resp.hex()))
        ser.close()
        if found:
            print("  PING OK:", found)
            break
        else:
            print("  no response")
    else:
        print("No Feetech motors answered on any baudrate")


if __name__ == "__main__":
    main()
