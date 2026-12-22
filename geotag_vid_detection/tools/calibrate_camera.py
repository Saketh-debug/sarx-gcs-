"""Compute camera intrinsics (K, D) from chessboard images. No camera values are assumed.

    python tools/calibrate_camera.py calib --cols 9 --rows 6 --square-mm 25
"""

import argparse
import glob
import math
import os
import sys

import cv2
import numpy as np
import yaml


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", help="folder of .png or .jpg images")
    ap.add_argument("--cols", type=int, required=True, help="inner corners along the long side")
    ap.add_argument("--rows", type=int, required=True, help="inner corners along the short side")
    ap.add_argument("--square-mm", type=float, required=True, help="measured square size")
    ap.add_argument("--rotate", type=int, choices=[0, 180], default=0,
                    help="180 if the orientation test shows the camera is upside down")
    ap.add_argument("--out", default="camera_calibration_new.yaml")
    args = ap.parse_args()

    obj = np.zeros((args.cols * args.rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)

    obj_pts, img_pts, names, size, sample = [], [], [], None, None
    # Skip the files these tools write themselves, which are not raw captures.
    paths = sorted(
        p for ext in ("*.png", "*.jpg") for p in glob.glob(os.path.join(args.folder, ext))
        if os.path.basename(p) not in ("preview.jpg", "undistorted_check.jpg")
    )
    for path in paths:
        img = cv2.imread(path)
        if args.rotate == 180:
            img = cv2.rotate(img, cv2.ROTATE_180)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if size is None:
            size = gray.shape[::-1]
        elif gray.shape[::-1] != size:
            sys.exit(f"{path} is {gray.shape[::-1]}, others are {size}. Do not mix resolutions.")
        found, corners = cv2.findChessboardCornersSB(gray, (args.cols, args.rows))
        if found:
            obj_pts.append(obj)
            img_pts.append(corners)
            names.append(os.path.basename(path))
            sample = img

    if len(img_pts) < 10:
        sys.exit(f"Board found in only {len(img_pts)} images; need at least 10 (aim for 30).")

    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)

    errors = []
    for o, i, r, t, name in zip(obj_pts, img_pts, rvecs, tvecs, names):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        diff = proj.reshape(-1, 2) - i.reshape(-1, 2)
        errors.append((float(np.sqrt((diff ** 2).sum(axis=1).mean())), name))

    w, h = size
    hfov = 2 * math.degrees(math.atan(w / (2 * K[0, 0])))
    vfov = 2 * math.degrees(math.atan(h / (2 * K[1, 1])))

    print(f"images used : {len(img_pts)}   size: {w}x{h}   rotate: {args.rotate}")
    print(f"RMS error   : {rms:.3f} px  (target below 0.5)")
    print(f"fx, fy      : {K[0, 0]:.1f}, {K[1, 1]:.1f}")
    print(f"cx, cy      : {K[0, 2]:.1f}, {K[1, 2]:.1f}  (image centre {w / 2:.0f}, {h / 2:.0f})")
    print(f"FOV (pinhole, before undistortion): {hfov:.1f} x {vfov:.1f} deg")
    print("worst images:", ", ".join(f"{n} {e:.2f}px" for e, n in sorted(errors, reverse=True)[:3]))

    with open(args.out, "w", encoding="utf-8") as f:
        yaml.safe_dump({
            "image_width": w, "image_height": h, "rotate_deg": args.rotate,
            "rms_error": float(rms), "hfov_deg": hfov, "vfov_deg": vfov,
            "K": K.tolist(), "D": D.ravel().tolist(),
        }, f, sort_keys=False)
    np.save(os.path.join(args.folder, "K.npy"), K)
    np.save(os.path.join(args.folder, "D.npy"), D)
    cv2.imwrite(os.path.join(args.folder, "undistorted_check.jpg"), cv2.undistort(sample, K, D))
    print(f"wrote {args.out}, plus K.npy, D.npy and undistorted_check.jpg in {args.folder}/")


if __name__ == "__main__":
    main()
