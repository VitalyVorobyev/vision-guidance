#!/usr/bin/env python3
"""Regenerate figures 4.4 and 4.5 of chapter 4 (standard library only).

    python3 book/scripts/make_figures_ch04.py

Builds and starts `vg-server` on a local port, runs `g7_housing_turntable` (lit) and
`g7_housing_turntable_photometric` for 0.2 s, and saves the tracker's input image of step 0
of each run (`/api/runs/{id}/frame/0`, source `tracker_input`), unmodified, as
`book/src/figures/g7-housing-lit.png` and `g7-housing-photometric.png`. Both runs use the
presets' seed (775), so the two frames show the same pose; the images are deterministic.
"""
import base64
import json
import os
import socket
import subprocess
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(ROOT, "book", "src", "figures")

FIGURES = [
    ("g7_housing_turntable", "g7-housing-lit.png"),
    ("g7_housing_turntable_photometric", "g7-housing-photometric.png"),
]


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def call(port, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(
        f"http://127.0.0.1:{port}{path}", data=data, headers={"content-type": "application/json"}
    )
    with urllib.request.urlopen(req, timeout=600) as r:
        return json.load(r)


def main():
    subprocess.run(
        ["cargo", "build", "--release", "--locked", "-p", "vg-server"], cwd=ROOT, check=True
    )
    port = free_port()
    server = subprocess.Popen(
        [os.path.join(ROOT, "target", "release", "vg-server"), "--port", str(port)], cwd=ROOT
    )
    try:
        for _ in range(100):
            try:
                call(port, "/api/health")
                break
            except OSError:
                time.sleep(0.1)
        for slug, name in FIGURES:
            cfg = call(port, f"/api/scenarios/{slug}/config")
            cfg["duration_s"] = 0.2
            run = call(port, "/api/run-config", {"config": cfg})
            frame = call(port, f"/api/runs/{run['run_id']}/frame/0")
            assert frame["source"] == "tracker_input", frame["source"]
            path = os.path.join(OUT, name)
            with open(path, "wb") as f:
                f.write(base64.b64decode(frame["png_base64"]))
            print(f"wrote {os.path.relpath(path, ROOT)}")
    finally:
        server.terminate()
        server.wait()


if __name__ == "__main__":
    sys.exit(main())
