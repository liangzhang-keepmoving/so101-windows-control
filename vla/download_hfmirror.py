"""Chunked download via hf-mirror.com (follows xet CDN redirect reliably)."""
import argparse
import subprocess
import time
from pathlib import Path

CHUNK = 32 * 1024 * 1024
TOTAL = 906712520


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default="digas99/smolvla_so101_tray_v1")
    ap.add_argument("--file", default="model.safetensors")
    ap.add_argument("--dir", required=True)
    a = ap.parse_args()
    url = f"https://hf-mirror.com/{a.repo}/resolve/main/{a.file}"
    dest = Path(a.dir) / a.file
    dest.parent.mkdir(parents=True, exist_ok=True)
    done = dest.stat().st_size if dest.exists() else 0
    if done >= TOTAL:
        print("already complete", flush=True)
        return
    if done > TOTAL:
        done = 0
    print(f"resume {done}/{TOTAL}", flush=True)
    with open(dest, "ab" if done else "wb") as f:
        while done < TOTAL:
            end = min(done + CHUNK - 1, TOTAL - 1)
            tmp = dest.with_suffix(".part")
            ok = False
            for attempt in range(8):
                cmd = ["curl.exe", "-s", "-L", "--retry", "2", "-r", f"{done}-{end}", "-o", str(tmp), "-w", "%{http_code}", url]
                try:
                    p = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
                    code = p.stdout.strip()
                    size = tmp.stat().st_size if tmp.exists() else 0
                    if code in ("206", "200") and size == end - done + 1:
                        f.write(tmp.read_bytes())
                        f.flush()
                        done += size
                        ok = True
                        print(f"  {done}/{TOTAL} ({done*100/TOTAL:.1f}%)", flush=True)
                        break
                    print(f"  retry {attempt+1}: code={code} size={size} expected={end-done+1}", flush=True)
                except Exception as e:
                    print(f"  retry {attempt+1}: {e}", flush=True)
                time.sleep(2)
            if not ok:
                raise RuntimeError(f"failed at {done}")
            tmp.unlink(missing_ok=True)
    print(f"DONE {dest} size={dest.stat().st_size}", flush=True)


if __name__ == "__main__":
    main()
