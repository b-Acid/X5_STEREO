#!/usr/bin/env python3
"""
Stereo Camera Web Server
Reads NV12 frames from POSIX shared memory and serves:
  - MJPEG preview streams (/stream/left, /stream/right)
  - REST API for recording control and ISP parameter adjustment
  - Static Web UI (/)
"""

import asyncio
import json
import mmap
import os
import socket
import struct
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from fastapi import FastAPI, HTTPException
from fastapi.responses import HTMLResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
import uvicorn

# ---------------------------------------------------------------------------
# Fisheye stereo rectifier (lazy-loaded on first use)
# ---------------------------------------------------------------------------
CALIB_PATH = Path(__file__).parent / "calib.yaml"

class FisheyeRectifier:
    def __init__(self, calib_path):
        fs = cv2.FileStorage(str(calib_path), cv2.FILE_STORAGE_READ)
        K_l = fs.getNode("K_l").mat()
        D_l = fs.getNode("D_l").mat()
        K_r = fs.getNode("K_r").mat()
        D_r = fs.getNode("D_r").mat()
        R1  = fs.getNode("R1").mat()
        R2  = fs.getNode("R2").mat()
        P1  = fs.getNode("P1").mat()
        P2  = fs.getNode("P2").mat()
        self.calib_w = int(fs.getNode("image_width").real())
        self.calib_h = int(fs.getNode("image_height").real())
        fs.release()
        sz = (self.calib_w, self.calib_h)
        self.map1_l, self.map2_l = cv2.fisheye.initUndistortRectifyMap(
            K_l, D_l, R1, P1[:3, :3], sz, cv2.CV_32FC1)
        self.map1_r, self.map2_r = cv2.fisheye.initUndistortRectifyMap(
            K_r, D_r, R2, P2[:3, :3], sz, cv2.CV_32FC1)
        print(f"[Rectifier] loaded {calib_path}, calib={self.calib_w}x{self.calib_h}")

    def rectify(self, left_bgr, right_bgr):
        """Input/output in display orientation (rotated 90° CW from sensor)."""
        # Un-rotate to calib space
        l = cv2.rotate(left_bgr,  cv2.ROTATE_90_COUNTERCLOCKWISE)
        r = cv2.rotate(right_bgr, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if l.shape[1] != self.calib_w or l.shape[0] != self.calib_h:
            l = cv2.resize(l, (self.calib_w, self.calib_h))
            r = cv2.resize(r, (self.calib_w, self.calib_h))
        l_rect = cv2.remap(l, self.map1_l, self.map2_l, cv2.INTER_LINEAR)
        r_rect = cv2.remap(r, self.map1_r, self.map2_r, cv2.INTER_LINEAR)
        # Re-rotate to display orientation
        return (cv2.rotate(l_rect, cv2.ROTATE_90_CLOCKWISE),
                cv2.rotate(r_rect, cv2.ROTATE_90_CLOCKWISE))


_rectifier: FisheyeRectifier = None

def get_rectifier():
    global _rectifier
    if _rectifier is None and CALIB_PATH.exists():
        try:
            _rectifier = FisheyeRectifier(CALIB_PATH)
        except Exception as e:
            print(f"[Rectifier] failed to load: {e}")
    return _rectifier

# ---------------------------------------------------------------------------
# Shared memory layout (must match web_bridge.h ShmHeader)
# ---------------------------------------------------------------------------
SHM_NAME      = "/stereo_preview"
SHM_MAGIC     = 0xCAFEBABE

# struct ShmHeader (128 bytes):
#   uint32 magic, width, height, seq
#   uint64 timestamp_ns
#   uint32 left_size, right_size, left_offset, right_offset
#   uint8  _pad[88]
SHM_HEADER_FMT  = "=IIII Q IIII 88s"
SHM_HEADER_SIZE = struct.calcsize(SHM_HEADER_FMT)
assert SHM_HEADER_SIZE == 128, f"Header size mismatch: {SHM_HEADER_SIZE}"

CTRL_SOCKET_PATH = "/tmp/stereo_ctrl.sock"
DEFAULT_OUTPUT_DIR = "/home/sunrise/record_data"

# ---------------------------------------------------------------------------
app = FastAPI(title="Stereo Camera Web Control")


# ---------------------------------------------------------------------------
# Shared memory reader
# ---------------------------------------------------------------------------
class ShmReader:
    def __init__(self):
        self._fd   = None
        self._mmap = None
        self._size = 0
        self._last_seq = 0
        self._open()

    def _open(self):
        try:
            fd = os.open(f"/dev/shm{SHM_NAME}", os.O_RDONLY)
        except FileNotFoundError:
            # Try the POSIX shm path on Linux
            try:
                fd = os.open(f"/dev/shm{SHM_NAME}", os.O_RDONLY)
            except Exception:
                fd = None

        if fd is None:
            # shm_open equivalent: /dev/shm/<name without leading slash>
            shm_path = f"/dev/shm/{SHM_NAME.lstrip('/')}"
            try:
                fd = os.open(shm_path, os.O_RDONLY)
            except Exception as e:
                print(f"[ShmReader] Cannot open shm {shm_path}: {e}")
                return

        try:
            st = os.fstat(fd)
            self._size = st.st_size
            if self._size < SHM_HEADER_SIZE:
                os.close(fd)
                return
            self._fd   = fd
            self._mmap = mmap.mmap(fd, self._size, access=mmap.ACCESS_READ)
            print(f"[ShmReader] Opened shm, size={self._size} bytes")
        except Exception as e:
            print(f"[ShmReader] mmap failed: {e}")
            os.close(fd)

    def _ensure_open(self):
        if self._mmap is None:
            self._open()

    def read_header(self):
        self._ensure_open()
        if self._mmap is None:
            return None
        try:
            self._mmap.seek(0)
            raw = self._mmap.read(SHM_HEADER_SIZE)
            fields = struct.unpack(SHM_HEADER_FMT, raw)
            magic, width, height, seq, ts_ns, left_sz, right_sz, left_off, right_off, _ = fields
            if magic != SHM_MAGIC:
                return None
            return {
                "width": width, "height": height, "seq": seq,
                "timestamp_ns": ts_ns,
                "left_size": left_sz,  "left_offset": left_off,
                "right_size": right_sz, "right_offset": right_off,
            }
        except Exception:
            return None

    def read_frame(self, side: str):
        """Return NV12 numpy array for given side ('left' or 'right'), or None."""
        self._ensure_open()
        if self._mmap is None:
            return None, 0
        try:
            hdr = self.read_header()
            if hdr is None:
                return None, 0
            w, h = hdr["width"], hdr["height"]
            offset = hdr["left_offset"] if side == "left" else hdr["right_offset"]
            size   = hdr["left_size"]   if side == "left" else hdr["right_size"]
            if size == 0 or offset + size > self._size:
                return None, hdr["seq"]
            self._mmap.seek(offset)
            data = self._mmap.read(size)
            arr = np.frombuffer(data, dtype=np.uint8)
            # NV12: Y (w*h) followed by interleaved UV (w*h/2)
            nv12 = arr.reshape((h * 3 // 2, w))
            bgr = cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12)
            return bgr, hdr["seq"]
        except Exception as e:
            print(f"[ShmReader] read_frame error: {e}")
            return None, 0

    def close(self):
        if self._mmap:
            self._mmap.close()
            self._mmap = None
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None


_shm = ShmReader()


# ---------------------------------------------------------------------------
# Unix socket command helper
# ---------------------------------------------------------------------------
def send_command(cmd_dict: dict, timeout: float = 5.0) -> dict:
    """Send JSON command to C++ stereo_recorder via Unix socket."""
    try:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        sock.connect(CTRL_SOCKET_PATH)
        payload = json.dumps(cmd_dict) + "\n"
        sock.sendall(payload.encode())
        data = b""
        while True:
            chunk = sock.recv(4096)
            if not chunk:
                break
            data += chunk
            if b"\n" in data:
                break
        sock.close()
        return json.loads(data.decode().strip())
    except FileNotFoundError:
        raise HTTPException(503, "C++ backend not running (socket not found)")
    except Exception as e:
        raise HTTPException(503, f"Backend communication error: {e}")


# ---------------------------------------------------------------------------
# MJPEG stream
# ---------------------------------------------------------------------------
PREVIEW_WIDTH  = 270
PREVIEW_HEIGHT = 320
JPEG_QUALITY   = 60

# CLAHE for preview enhancement (does not affect recording)
_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


async def mjpeg_stream(side: str):
    """Async generator yielding MJPEG boundary frames."""
    global _shm
    last_seq = -1

    while True:
        bgr, seq = _shm.read_frame(side)

        if bgr is None:
            # No data yet — send a placeholder grey frame
            bgr = np.full((PREVIEW_HEIGHT, PREVIEW_WIDTH, 3), 64, dtype=np.uint8)
            cv2.putText(bgr, "Waiting...", (20, PREVIEW_HEIGHT // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (200, 200, 200), 2)
            seq = last_seq  # don't advance

        if seq == last_seq and last_seq != -1:
            await asyncio.sleep(1 / 10)
            continue

        last_seq = seq
        bgr = cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
        small = cv2.resize(bgr, (PREVIEW_WIDTH, PREVIEW_HEIGHT))
        # Apply CLAHE on luminance only; color correction is done by ISP AWB
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)
        lab[:, :, 0] = _clahe.apply(lab[:, :, 0])
        small = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
        ok, jpeg_buf = cv2.imencode(".jpg", small,
                                    [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            frame_bytes = jpeg_buf.tobytes()
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n\r\n"
                   + frame_bytes + b"\r\n")

        await asyncio.sleep(1 / 10)


@app.get("/stream/left")
async def stream_left():
    return StreamingResponse(
        mjpeg_stream("left"),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@app.get("/stream/right")
async def stream_right():
    return StreamingResponse(
        mjpeg_stream("right"),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


# ---------------------------------------------------------------------------
# Recording control
# ---------------------------------------------------------------------------
@app.post("/record/start")
async def record_start(output_dir: str = DEFAULT_OUTPUT_DIR, fps: int = 10):
    return send_command({"cmd": "start_record", "output_dir": output_dir, "fps": fps})


@app.post("/record/stop")
async def record_stop():
    return send_command({"cmd": "stop_record"})


# ---------------------------------------------------------------------------
# Snapshot / capture
# ---------------------------------------------------------------------------
@app.post("/capture")
async def capture(output_dir: str = DEFAULT_OUTPUT_DIR):
    """Save current left+right frames as PNG files."""
    os.makedirs(output_dir, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    left_bgr, _  = _shm.read_frame("left")
    right_bgr, _ = _shm.read_frame("right")

    saved = []
    if left_bgr is not None:
        left_bgr = cv2.rotate(left_bgr, cv2.ROTATE_90_CLOCKWISE)
        left_path = os.path.join(output_dir, f"left_{ts}.png")
        cv2.imwrite(left_path, left_bgr)
        saved.append(left_path)
    if right_bgr is not None:
        right_bgr = cv2.rotate(right_bgr, cv2.ROTATE_90_CLOCKWISE)
        right_path = os.path.join(output_dir, f"right_{ts}.png")
        cv2.imwrite(right_path, right_bgr)
        saved.append(right_path)

    if not saved:
        raise HTTPException(503, "No frame data available")

    return {"ok": True, "files": saved}


# ---------------------------------------------------------------------------
# ISP parameters
# ---------------------------------------------------------------------------
@app.post("/isp/auto_awb")
async def auto_awb():
    """Unlock AE/AWB, let it converge, then re-lock both cameras (~5s)."""
    return send_command({"cmd": "auto_awb"})


@app.get("/isp")
async def get_isp():
    return send_command({"cmd": "get_status"})


@app.post("/isp")
async def set_isp(
    exp_time:   float = 0.0,
    again:      float = 0.0,
    dgain:      float = 0.0,
    awb_rgain:  float = 0.0,
    awb_grgain: float = 0.0,
    awb_gbgain: float = 0.0,
    awb_bgain:  float = 0.0,
):
    cmd = {
        "cmd":        "set_isp",
        "exp_time":   exp_time,
        "again":      again,
        "dgain":      dgain,
        "awb_rgain":  awb_rgain,
        "awb_grgain": awb_grgain,
        "awb_gbgain": awb_gbgain,
        "awb_bgain":  awb_bgain,
    }
    return send_command(cmd)


# ---------------------------------------------------------------------------
# Status
# ---------------------------------------------------------------------------
@app.get("/status")
async def get_status():
    return send_command({"cmd": "get_status"})


# ---------------------------------------------------------------------------
# Web UI — serve index.html
# ---------------------------------------------------------------------------
WEB_DIR = Path(__file__).parent / "web"

@app.get("/", response_class=HTMLResponse)
async def index():
    html_path = WEB_DIR / "index.html"
    if html_path.exists():
        return HTMLResponse(content=html_path.read_text())
    return HTMLResponse("<h1>Web UI not found</h1><p>Place web/index.html next to web_server.py</p>")


# Mount static assets (CSS/JS if any)
if WEB_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8080, log_level="info")
