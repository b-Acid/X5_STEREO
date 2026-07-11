#!/usr/bin/env python3
"""
Stereo rectification using fisheye calibration YAML.
Usage:
  python3 rectify_preview.py <calib.yaml> <file.sraw> [--frame <n>] [--out <path>]
  python3 rectify_preview.py <calib.yaml> <left.jpg> <right.jpg> [--out <path>]
"""
import argparse
import sys
import struct
import numpy as np
import cv2

FILE_HDR_FMT  = "=8sIIIII"
FILE_HDR_SIZE = struct.calcsize(FILE_HDR_FMT)
FRAME_HDR_FMT  = "=IIQQI I"
FRAME_HDR_SIZE = struct.calcsize(FRAME_HDR_FMT)
SRAW_MAGIC    = b'SRAW\x00\x01\x00\x00'
FRAME_MARKER  = 0x0F1A4E01


def read_sraw_frame(path, idx=0):
    with open(path, "rb") as f:
        raw = f.read(FILE_HDR_SIZE); f.read(4)
        magic, _, w, h, fps, _ = struct.unpack(FILE_HDR_FMT, raw)
        assert magic == SRAW_MAGIC
        for i in range(idx + 1):
            fh = f.read(FRAME_HDR_SIZE)
            if len(fh) < FRAME_HDR_SIZE:
                return None, None, w, h
            _, fid, ts, sts, lsz, rsz = struct.unpack(FRAME_HDR_FMT, fh)
            l = f.read(lsz); r = f.read(rsz)
    return l, r, w, h


def nv12_to_bgr(data, w, h):
    arr = np.frombuffer(data, dtype=np.uint8).reshape((h * 3 // 2, w))
    return cv2.cvtColor(arr, cv2.COLOR_YUV2BGR_NV12)


class FisheyeRectifier:
    def __init__(self, calib_path):
        fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
        self.K_l = fs.getNode("K_l").mat()
        self.D_l = fs.getNode("D_l").mat()
        self.K_r = fs.getNode("K_r").mat()
        self.D_r = fs.getNode("D_r").mat()
        self.R1  = fs.getNode("R1").mat()
        self.R2  = fs.getNode("R2").mat()
        self.P1  = fs.getNode("P1").mat()
        self.P2  = fs.getNode("P2").mat()
        self.calib_w = int(fs.getNode("image_width").real())
        self.calib_h = int(fs.getNode("image_height").real())
        fs.release()
        self._build_maps()

    def _build_maps(self):
        img_size = (self.calib_w, self.calib_h)
        # fisheye uses only the 3x3 part of P
        self.map1_l, self.map2_l = cv2.fisheye.initUndistortRectifyMap(
            self.K_l, self.D_l, self.R1, self.P1[:3, :3], img_size, cv2.CV_32FC1)
        self.map1_r, self.map2_r = cv2.fisheye.initUndistortRectifyMap(
            self.K_r, self.D_r, self.R2, self.P2[:3, :3], img_size, cv2.CV_32FC1)

    def rectify(self, left_bgr, right_bgr):
        """
        Input: images in display orientation (rotated 90° CW, so 1280×1088 tall).
        Internally un-rotates to calib space, rectifies, re-rotates for output.
        Returns rectified images in display orientation.
        """
        # Un-rotate to calib space (1280×1088 wide)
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

    def rectify_raw(self, left_bgr, right_bgr):
        """
        Input: images already in calib space (1280×1088 wide).
        Returns rectified images in calib space (no rotation).
        """
        if left_bgr.shape[1] != self.calib_w or left_bgr.shape[0] != self.calib_h:
            left_bgr  = cv2.resize(left_bgr,  (self.calib_w, self.calib_h))
            right_bgr = cv2.resize(right_bgr, (self.calib_w, self.calib_h))
        l_rect = cv2.remap(left_bgr,  self.map1_l, self.map2_l, cv2.INTER_LINEAR)
        r_rect = cv2.remap(right_bgr, self.map1_r, self.map2_r, cv2.INTER_LINEAR)
        return l_rect, r_rect


def draw_epipolar(left_rect, right_rect, step=60):
    sbs = np.hstack([left_rect, right_rect])
    for y in range(0, sbs.shape[0], step):
        cv2.line(sbs, (0, y), (sbs.shape[1], y), (0, 255, 0), 1)
    return sbs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("calib")
    parser.add_argument("input",     help=".sraw or left image")
    parser.add_argument("right_img", nargs="?")
    parser.add_argument("--frame",   type=int, default=0)
    parser.add_argument("--out",     default="/tmp/rectified.jpg")
    args = parser.parse_args()

    rectifier = FisheyeRectifier(args.calib)
    print(f"Calib: {rectifier.calib_w}x{rectifier.calib_h} (fisheye)")

    if args.input.endswith(".sraw"):
        l_raw, r_raw, w, h = read_sraw_frame(args.input, args.frame)
        left_bgr  = cv2.rotate(nv12_to_bgr(l_raw, w, h), cv2.ROTATE_90_CLOCKWISE)
        right_bgr = cv2.rotate(nv12_to_bgr(r_raw, w, h), cv2.ROTATE_90_CLOCKWISE)
    else:
        left_bgr  = cv2.imread(args.input)
        right_bgr = cv2.imread(args.right_img)

    left_rect, right_rect = rectifier.rectify(left_bgr, right_bgr)

    cv2.imwrite(args.out.replace(".jpg", "_left.jpg"),  left_rect,  [cv2.IMWRITE_JPEG_QUALITY, 92])
    cv2.imwrite(args.out.replace(".jpg", "_right.jpg"), right_rect, [cv2.IMWRITE_JPEG_QUALITY, 92])

    # Epipolar viz in calib space (horizontal lines)
    l_c = cv2.rotate(left_rect,  cv2.ROTATE_90_COUNTERCLOCKWISE)
    r_c = cv2.rotate(right_rect, cv2.ROTATE_90_COUNTERCLOCKWISE)
    vis = draw_epipolar(l_c, r_c)
    scale = min(1.0, 1400 / vis.shape[1])
    vis = cv2.resize(vis, (int(vis.shape[1]*scale), int(vis.shape[0]*scale)))
    cv2.imwrite(args.out, vis, [cv2.IMWRITE_JPEG_QUALITY, 88])

    print(f"Epipolar: {args.out}")
    print(f"Left:     {args.out.replace('.jpg','_left.jpg')}")
    print(f"Right:    {args.out.replace('.jpg','_right.jpg')}")


if __name__ == "__main__":
    main()
