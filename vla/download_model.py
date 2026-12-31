"""Chunked resumable downloader for Hugging Face LFS files (proxy-friendly)."""
import argparse
import os
import sys
import time
import urllib.request
from pathlib import Path

CHUNK = 8 * 1024 * 1024


def download(url: str, dest: Path):
    req = urllib.request.Request(url, method="HEAD")
    with urllib.request.urlopen(req, timeout=30) as r:
        total = int(r.headers["Content-Length"])
        accept = r.headers.get("Accept-Ranges", "")
    print(f"total={total} accept-ranges={accept}", flush=True)
    dest.parent.mkdir(parents=True, exist_ok=True)
    # Resume from existing valid prefix if sizes match
    done = dest.stat().st_size if dest.exists() else 0
    if done > total:
        done = 0
    mode = "ab" if done else "wb"
    print(f"resume from {done}/{total}", flush=True)
    with open(dest, mode) as f:
        while done < total:
            end = min(done + CHUNK - 1, total - 1)
            ok = False
            for attempt in range(10):
                try:
                    req = urllib.request.Request(url, headers={"Range": f"bytes={done}-{end}"})
                    with urllib.request.urlopen(req, timeout=60) as r:
                        data = r.read()
                    if len(data) != end - done + 1:
                        raise RuntimeError(f"short chunk {len(data)}")
                    f.write(data)
                    f.flush()
                    done += len(data)
                    ok = True
                    print(f"  {done}/{total} ({done*100/total:.1f}%)", flush=True)
                    break
                except Exception as e:
                    print(f"  retry {attempt+1} at {done}: {e}", flush=True)
                    time.sleep(1.5)
            if not ok:
                raise RuntimeError(f"failed at offset {done}")
    print(f"DONE {dest} size={dest.stat().st_size}", flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default="lerobot/smolvla_base")
    ap.add_argument("--file", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--url", default=None)
    a = ap.parse_args()
    url = a.url or f"https://huggingface.co/{a.repo}/resolve/main/{a.file}"
    download(url, Path(a.dir) / a.file)
