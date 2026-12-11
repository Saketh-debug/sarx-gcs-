"""Fine-tune YOLO26n for rotation-invariant overhead/nadir survivor detection.

Builds a curated training set combining:
  1. COCO128 person images (filtered to person class 0) for general human appearance.
  2. Real unannotated drone flight frames (auto-labeled via 4-rotation TTA teacher).
  3. Clean field background frames (hard negatives to suppress terrain false positives).
  4. Synthetic nadir composites (person crops rotated 0..360 deg onto clean field terrain).

Trains with full 360-deg rotation augmentation (degrees=180.0, flipud=0.5, fliplr=0.5),
evaluates on held-out flight frames, and optionally exports to NCNN / ONNX.
"""

from __future__ import annotations

import argparse
import os
import random
import shutil
import time
import urllib.request
import zipfile
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parent.parent


def _download_coco128(work_dir: Path) -> Path:
    ds_dir = work_dir / "coco128"
    if (ds_dir / "images" / "train2017").is_dir():
        return ds_dir
    zip_path = work_dir / "coco128.zip"
    if not zip_path.is_file():
        url = "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip"
        print(f"[finetune] Downloading coco128 from {url}...")
        urllib.request.urlretrieve(url, zip_path)
    with zipfile.ZipFile(zip_path, "r") as zf:
        zf.extractall(work_dir)
    return ds_dir


def _unrotate_box(
    x1: float, y1: float, x2: float, y2: float, rot_code: int | None, orig_w: int, orig_h: int
) -> Tuple[float, float, float, float]:
    """Map xyxy box from rotated image coordinates back to original (orig_w, orig_h)."""
    if rot_code is None:
        return x1, y1, x2, y2
    if rot_code == cv2.ROTATE_90_CLOCKWISE:
        # rot_x = orig_h - 1 - orig_y, rot_y = orig_x
        nx1, nx2 = y1, y2
        ny1, ny2 = orig_h - x2, orig_h - x1
        return min(nx1, nx2), min(ny1, ny2), max(nx1, nx2), max(ny1, ny2)
    if rot_code == cv2.ROTATE_180:
        nx1, nx2 = orig_w - x2, orig_w - x1
        ny1, ny2 = orig_h - y2, orig_h - y1
        return min(nx1, nx2), min(ny1, ny2), max(nx1, nx2), max(ny1, ny2)
    if rot_code == cv2.ROTATE_90_COUNTERCLOCKWISE:
        # rot_x = orig_y, rot_y = orig_w - 1 - orig_x
        nx1, nx2 = orig_w - y2, orig_w - y1
        ny1, ny2 = x1, x2
        return min(nx1, nx2), min(ny1, ny2), max(nx1, nx2), max(ny1, ny2)
    return x1, y1, x2, y2


def _has_green_overlay(frame: np.ndarray) -> bool:
    """Detect bright green (0, 220, 0) annotation rectangles drawn by pi_scout_runner."""
    b, g, r = cv2.split(frame)
    green_mask = (g > 200) & (r < 40) & (b < 40)
    return int(np.count_nonzero(green_mask)) > 120


def _xyxy_to_yolo(x1: float, y1: float, x2: float, y2: float, w: int, h: int) -> str:
    cx = max(0.0, min(1.0, ((x1 + x2) / 2.0) / w))
    cy = max(0.0, min(1.0, ((y1 + y2) / 2.0) / h))
    bw = max(0.001, min(1.0, (x2 - x1) / w))
    bh = max(0.001, min(1.0, (y2 - y1) / h))
    return f"0 {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}"


def build_dataset(
    work_dir: Path,
    base_weights: Path,
    video_paths: List[Path],
    seed: int = 42,
) -> Path:
    rng = random.Random(seed)
    ds_root = work_dir / "nadir_person_ds"
    if ds_root.exists():
        shutil.rmtree(ds_root)
    for split in ("train", "val"):
        (ds_root / "images" / split).mkdir(parents=True, exist_ok=True)
        (ds_root / "labels" / split).mkdir(parents=True, exist_ok=True)

    coco_dir = _download_coco128(work_dir)
    coco_img_dir = coco_dir / "images" / "train2017"
    coco_lbl_dir = coco_dir / "labels" / "train2017"

    # 1. Collect COCO128 person images + crops
    person_crops: List[np.ndarray] = []
    coco_samples: List[Tuple[Path, List[str]]] = []
    for lbl_path in sorted(coco_lbl_dir.glob("*.txt")):
        lines = [ln.strip() for ln in lbl_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
        p_lines = [ln for ln in lines if ln.split()[0] == "0"]
        if not p_lines:
            continue
        img_path = coco_img_dir / f"{lbl_path.stem}.jpg"
        if not img_path.is_file():
            continue
        coco_samples.append((img_path, p_lines))

        img = cv2.imread(str(img_path))
        if img is not None:
            ih, iw = img.shape[:2]
            for pl in p_lines:
                _, cx, cy, bw, bh = map(float, pl.split()[:5])
                if bw * iw >= 36 and bh * ih >= 48:
                    x1 = max(0, int((cx - bw / 2.0) * iw))
                    y1 = max(0, int((cy - bh / 2.0) * ih))
                    x2 = min(iw, int((cx + bw / 2.0) * iw))
                    y2 = min(ih, int((cy + bh / 2.0) * ih))
                    crop = img[y1:y2, x1:x2]
                    if crop.size > 0 and len(person_crops) < 80:
                        person_crops.append(crop)

    rng.shuffle(coco_samples)
    for idx, (img_path, p_lines) in enumerate(coco_samples):
        split = "val" if idx % 6 == 0 else "train"
        dst_img = ds_root / "images" / split / f"coco_{img_path.name}"
        dst_lbl = ds_root / "labels" / split / f"coco_{img_path.stem}.txt"
        shutil.copy2(img_path, dst_img)
        dst_lbl.write_text("\n".join(p_lines) + "\n", encoding="utf-8")

    # 2. Extract clean flight negatives + TTA pseudo-labeled positives
    teacher = YOLO(str(base_weights))
    bg_frames: List[np.ndarray] = []
    real_pos_count = 0
    neg_count = 0

    for v_idx, vp in enumerate(video_paths):
        if not vp.is_file():
            continue
        cap = cv2.VideoCapture(str(vp))
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for fidx in range(0, total, 12):
            cap.set(cv2.CAP_PROP_POS_FRAMES, fidx)
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            if frame.shape[0] > 36:
                frame = frame[36:, :, :]
            if _has_green_overlay(frame):
                continue

            fh, fw = frame.shape[:2]
            # Check 4-rotation teacher at 960px
            best_boxes = []
            for rcode in (None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_180, cv2.ROTATE_90_COUNTERCLOCKWISE):
                rimg = frame if rcode is None else cv2.rotate(frame, rcode)
                res = teacher.predict(rimg, conf=0.30, classes=[0], imgsz=960, verbose=False)[0]
                if len(res.boxes) > 0:
                    for b in res.boxes:
                        bx1, by1, bx2, by2 = b.xyxy[0].cpu().numpy().tolist()
                        ux1, uy1, ux2, uy2 = _unrotate_box(bx1, by1, bx2, by2, rcode, fw, fh)
                        conf_v = float(b.conf[0])
                        best_boxes.append((ux1, uy1, ux2, uy2, conf_v))

            if best_boxes:
                # NMS across 4 rotations
                boxes_xywh = [[int(x1), int(y1), int(x2 - x1), int(y2 - y1)] for x1, y1, x2, y2, _ in best_boxes]
                scores = [c for _, _, _, _, c in best_boxes]
                keep = cv2.dnn.NMSBoxes(boxes_xywh, scores, 0.30, 0.45)
                lbls = []
                for k in keep:
                    ki = k[0] if isinstance(k, (list, tuple, np.ndarray)) else int(k)
                    x1, y1, x2, y2, _ = best_boxes[ki]
                    lbls.append(_xyxy_to_yolo(x1, y1, x2, y2, fw, fh))
                if lbls:
                    split = "val" if real_pos_count % 5 == 0 else "train"
                    stem = f"real_v{v_idx}_f{fidx:04d}"
                    cv2.imwrite(str(ds_root / "images" / split / f"{stem}.jpg"), frame)
                    (ds_root / "labels" / split / f"{stem}.txt").write_text("\n".join(lbls) + "\n", encoding="utf-8")
                    real_pos_count += 1
            elif fidx % 12 == 0 and neg_count < 35:
                bg_frames.append(frame.copy())
                split = "val" if neg_count % 5 == 0 else "train"
                stem = f"bg_v{v_idx}_f{fidx:04d}"
                cv2.imwrite(str(ds_root / "images" / split / f"{stem}.jpg"), frame)
                (ds_root / "labels" / split / f"{stem}.txt").write_text("", encoding="utf-8")
                neg_count += 1
        cap.release()

    # 3. Synthesize rotated top-down scale person composites on clean field backgrounds
    synth_count = 0
    if bg_frames and person_crops:
        for s_idx in range(60):
            bg = rng.choice(bg_frames).copy()
            bh, bw = bg.shape[:2]
            lbls = []
            for _ in range(rng.randint(1, 3)):
                crop = rng.choice(person_crops)
                ch, cw = crop.shape[:2]
                # Target aerial size ~38-95 px
                target_h = rng.randint(38, 95)
                scale = target_h / max(1, ch)
                nw = max(16, int(cw * scale))
                nh = max(16, int(ch * scale))
                resized = cv2.resize(crop, (nw, nh), interpolation=cv2.INTER_LINEAR)

                # Rotate arbitrarily 0..360 deg on a transparent/masked patch
                angle = rng.uniform(0, 360)
                M = cv2.getRotationMatrix2D((nw / 2.0, nh / 2.0), angle, 1.0)
                cos_a, sin_a = abs(M[0, 0]), abs(M[0, 1])
                rw = int(nh * sin_a + nw * cos_a)
                rh = int(nh * cos_a + nw * sin_a)
                M[0, 2] += (rw / 2.0) - nw / 2.0
                M[1, 2] += (rh / 2.0) - nh / 2.0
                rot_crop = cv2.warpAffine(resized, M, (rw, rh), borderValue=(0, 0, 0))
                mask = cv2.warpAffine(np.full((nh, nw), 255, dtype=np.uint8), M, (rw, rh), borderValue=0)

                if rw + 10 >= bw or rh + 10 >= bh:
                    continue
                px = rng.randint(5, bw - rw - 5)
                py = rng.randint(45, bh - rh - 5)
                roi = bg[py : py + rh, px : px + rw]
                m2 = mask > 128
                # Blend slightly to match outdoor haze
                blended = cv2.addWeighted(rot_crop, 0.88, roi, 0.12, 8)
                roi[m2] = blended[m2]
                lbls.append(_xyxy_to_yolo(px, py, px + rw, py + rh, bw, bh))

            if lbls:
                split = "val" if s_idx % 6 == 0 else "train"
                stem = f"synth_{s_idx:04d}"
                cv2.imwrite(str(ds_root / "images" / split / f"{stem}.jpg"), bg)
                (ds_root / "labels" / split / f"{stem}.txt").write_text("\n".join(lbls) + "\n", encoding="utf-8")
                synth_count += 1

    yaml_path = ds_root / "data.yaml"
    yaml_path.write_text(
        f"path: {ds_root}\ntrain: images/train\nval: images/val\nnc: 1\nnames:\n  0: person\n",
        encoding="utf-8",
    )
    print(
        f"[finetune] Dataset ready at {ds_root}: coco={len(coco_samples)}, "
        f"real_flight_pos={real_pos_count}, bg_neg={neg_count}, synth_nadir={synth_count}"
    )
    return yaml_path


def main() -> None:
    p = argparse.ArgumentParser(description="Fine-tune YOLO26n for nadir rotation-invariant survivor detection")
    p.add_argument("--weights", default=str(ROOT / "models" / "yolo26n.pt"))
    p.add_argument("--work-dir", default=str(ROOT / ".finetune_work"))
    p.add_argument("--epochs", type=int, default=10)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--batch", type=int, default=8)
    p.add_argument("--freeze", type=int, default=10, help="Freeze backbone layers to preserve close-up/general recall")
    p.add_argument("--out-pt", default=str(ROOT / "models" / "yolo26n_nadir.pt"))
    p.add_argument("--export-ncnn", action="store_true", help="Also export fine-tuned weights to NCNN and ONNX")
    args = p.parse_args()

    work_dir = Path(args.work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    pi_out = ROOT.parent.parent / "pi_outputs"
    videos = [
        ROOT / "output" / "2026-12-10_11-40-22" / "2026-12-10_11-40-22.mp4",
        ROOT / "output" / "2026-12-10_11-32-09" / "2026-12-10_11-32-09.mp4",
        pi_out / "2026-12-10_09-10-46" / "2026-12-10_09-10-46.mp4",
        pi_out / "2026-12-10_09-58-45" / "2026-12-10_09-58-45.mp4",
    ]
    data_yaml = build_dataset(work_dir, Path(args.weights), videos)

    model = YOLO(args.weights)
    t0 = time.monotonic()
    results = model.train(
        data=str(data_yaml),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        freeze=args.freeze,
        device="cpu",
        workers=4,
        project=str(work_dir / "runs"),
        name="nadir_yolo26n",
        exist_ok=True,
        degrees=180.0,
        flipud=0.5,
        fliplr=0.5,
        scale=0.6,
        mosaic=0.7,
        hsv_v=0.35,
        lr0=0.001,
        patience=5,
        verbose=True,
    )
    print(f"[finetune] Training finished in {time.monotonic() - t0:.1f}s")

    best_pt = Path(results.save_dir) / "weights" / "best.pt"
    if not best_pt.is_file():
        best_pt = Path(results.save_dir) / "weights" / "last.pt"
    out_pt = Path(args.out_pt)
    out_pt.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best_pt, out_pt)
    print(f"[finetune] Saved fine-tuned weights -> {out_pt}")

    if args.export_ncnn:
        ft = YOLO(str(out_pt))
        exported_ncnn = Path(ft.export(format="ncnn", imgsz=args.imgsz))
        print(f"[finetune] Exported NCNN -> {exported_ncnn}")
        exported_onnx = Path(ft.export(format="onnx", imgsz=args.imgsz))
        print(f"[finetune] Exported ONNX -> {exported_onnx}")


if __name__ == "__main__":
    main()
