#!/usr/bin/env python3
"""
Decode a .sraw file and save sampled frames as JPEG for inspection.
Usage:
  python3 decode_sraw.py <file.sraw> [--out-dir <dir>] [--every <n>] [--max <n>] [--rotate]
"""
import argparse
import os
import struct
import sys

import cv2
import numpy as np

# File header: 32 bytes
# uint8[8] magic, uint32 version, width, height, fps, format, reserved
FILE_HDR_FMT  = "=8sIIIIII"
FILE_HDR_SIZE = struct.calcsize(FILE_HDR_FMT)   # 36 bytes... let's check
# Actually: 8 + 4*6 = 32 bytes
FILE_HDR_FMT  = "=8sIIIII"   # magic(8) version width height fps format  (reserved not stored separately)
FILE_HDR_SIZE = struct.calcsize(FILE_HDR_FMT)

# Frame header: 32 bytes
# uint32 marker, frame_id, uint64 timestamp_ns, sys_ts_ns, uint32 left_size, right_size
FRAME_HDR_FMT  = "=IIQQI I"
FRAME_HDR_SIZE = struct.calcsize(FRAME_HDR_FMT)

SRAW_MAGIC   = b'SRAW\x00\x01\x00\x00'
FRAME_MARKER = 0x0F1A4E01


def parse_file_header(f):
    raw = f.read(FILE_HDR_SIZE)
    if len(raw) < FILE_HDR_SIZE:
        return None
    magic, version, width, height, fps, fmt = struct.unpack(FILE_HDR_FMT, raw)
    # reserved field — read it too (4 bytes) so we're at offset 32
    f.read(4)
    return {"magic": magic, "version": version,
            "width": width, "height": height, "fps": fps, "format": fmt}


def parse_frame_header(f):
    raw = f.read(FRAME_HDR_SIZE)
    if len(raw) < FRAME_HDR_SIZE:
        return None
    marker, frame_id, ts_ns, sys_ts_ns, left_size, right_size = struct.unpack(FRAME_HDR_FMT, raw)
    return {"marker": marker, "frame_id": frame_id,
            "ts_ns": ts_ns, "sys_ts_ns": sys_ts_ns,
            "left_size": left_size, "right_size": right_size}


def nv12_to_bgr(data: bytes, w: int, h: int) -> np.ndarray:
    arr = np.frombuffer(data, dtype=np.uint8)
    nv12 = arr.reshape((h * 3 // 2, w))
    return cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("sraw", help=".sraw file path")
    parser.add_argument("--out-dir", default="/tmp/sraw_frames", help="output directory")
    parser.add_argument("--every",   type=int, default=30,  help="save every N frames (default 30)")
    parser.add_argument("--max",     type=int, default=20,  help="max frames to save (default 20)")
    parser.add_argument("--rotate",  action="store_true",   help="rotate 90° clockwise")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)

    with open(args.sraw, "rb") as f:
        hdr = parse_file_header(f)
        if hdr is None:
            print("ERROR: file too short"); sys.exit(1)
        if hdr["magic"] != SRAW_MAGIC:
            print(f"ERROR: bad magic {hdr['magic']}"); sys.exit(1)

        w, h = hdr["width"], hdr["height"]
        print(f"File: {args.sraw}")
        print(f"  {w}x{h}  fps={hdr['fps']}  format={'NV12' if hdr['format']==0 else hdr['format']}")

        saved = 0
        frame_idx = 0

        while saved < args.max:
            fhdr = parse_frame_header(f)
            if fhdr is None:
                break
            if fhdr["marker"] != FRAME_MARKER:
                print(f"ERROR: bad frame marker at frame {frame_idx}: 0x{fhdr['marker']:08X}")
                break

            left_data  = f.read(fhdr["left_size"])
            right_data = f.read(fhdr["right_size"])

            if len(left_data) < fhdr["left_size"] or len(right_data) < fhdr["right_size"]:
                print(f"Truncated at frame {frame_idx}")
                break

            if frame_idx % args.every == 0:
                ts_ms = fhdr["ts_ns"] / 1e6
                print(f"  frame {fhdr['frame_id']:4d}  ts={ts_ms:.1f}ms  "
                      f"left={fhdr['left_size']} right={fhdr['right_size']}")

                left_bgr  = nv12_to_bgr(left_data,  w, h)
                right_bgr = nv12_to_bgr(right_data, w, h)

                if args.rotate:
                    left_bgr  = cv2.rotate(left_bgr,  cv2.ROTATE_90_CLOCKWISE)
                    right_bgr = cv2.rotate(right_bgr, cv2.ROTATE_90_CLOCKWISE)

                cv2.imwrite(os.path.join(args.out_dir, f"frame{fhdr['frame_id']:04d}_left.jpg"),  left_bgr,  [cv2.IMWRITE_JPEG_QUALITY, 90])
                cv2.imwrite(os.path.join(args.out_dir, f"frame{fhdr['frame_id']:04d}_right.jpg"), right_bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
                saved += 1

            frame_idx += 1

    print(f"\nDone. {saved} frame pairs saved to {args.out_dir}")
    print(f"Total frames scanned: {frame_idx}")


if __name__ == "__main__":
    main()
