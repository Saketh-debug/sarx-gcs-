"""
Pure NCNN Person Detector (YOLO26n/YOLO11n NCNN) for Raspberry Pi 5 ARM NEON.
Zero PyTorch / Ultralytics overhead at runtime to prevent memory leaks,
OpenMP thread contention, and C++ segfaults.
Filters strictly for class 0 ('person') and records per-frame inference_ms.
"""

import os
import time
from typing import List, Tuple
import cv2
import numpy as np

from ..core.types import BoundingBox, Detection
from .base import BaseDetector


class NcnnPersonDetector(BaseDetector):
    """Lightweight YOLO NCNN detector using native ncnn Python bindings."""

    def __init__(
        self,
        model_path: str = "models/yolo26n_ncnn_model",
        confidence_threshold: float = 0.25,
        nms_threshold: float = 0.45,
        imgsz: int = 640,
        num_threads: int = 4,
    ):
        if not 0.0 <= confidence_threshold <= 1.0:
            raise ValueError("confidence_threshold must be between 0 and 1")
        if not 0.0 <= nms_threshold <= 1.0:
            raise ValueError("nms_threshold must be between 0 and 1")
        if imgsz <= 0 or imgsz % 32 != 0:
            raise ValueError("imgsz must be a positive multiple of 32")

        resolved = model_path
        if not os.path.exists(resolved):
            alt_path = os.path.join(os.path.dirname(__file__), "..", "..", model_path)
            if os.path.exists(alt_path):
                resolved = os.path.abspath(alt_path)
            else:
                raise FileNotFoundError(f"YOLO NCNN model not found: {model_path}")

        param_path = os.path.join(resolved, "model.ncnn.param")
        bin_path = os.path.join(resolved, "model.ncnn.bin")
        if not os.path.isfile(param_path) or not os.path.isfile(bin_path):
            raise FileNotFoundError(
                f"NCNN param/bin files not found in {resolved}"
            )

        # NCNN graphs have static input/anchor shapes; sync imgsz to metadata.yaml if exported differently
        meta_path = os.path.join(resolved, "metadata.yaml")
        if os.path.isfile(meta_path):
            try:
                import yaml
                with open(meta_path, "r", encoding="utf-8") as mf:
                    meta = yaml.safe_load(mf) or {}
                meta_imgsz = meta.get("imgsz")
                if isinstance(meta_imgsz, list) and len(meta_imgsz) >= 1:
                    exported_sz = int(meta_imgsz[0])
                    if exported_sz > 0 and exported_sz % 32 == 0 and exported_sz != int(imgsz):
                        print(
                            f"[WARN] NCNN model {resolved} was exported at imgsz={exported_sz} "
                            f"(config requested {imgsz}); using exported imgsz={exported_sz}."
                        )
                        imgsz = exported_sz
            except Exception:
                pass

        import ncnn

        self._ncnn = ncnn
        self.model_path = resolved
        self.confidence_threshold = float(confidence_threshold)
        self.nms_threshold = float(nms_threshold)
        self.imgsz = int(imgsz)
        self.num_threads = max(1, int(num_threads))
        self.last_inference_ms: float = 0.0

        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = False
        self.net.opt.num_threads = self.num_threads
        if self.net.load_param(param_path) != 0:
            raise RuntimeError(f"Failed to load NCNN param: {param_path}")
        if self.net.load_model(bin_path) != 0:
            raise RuntimeError(f"Failed to load NCNN model: {bin_path}")

    @staticmethod
    def _letterbox(
        img: np.ndarray,
        new_shape: Tuple[int, int] = (640, 640),
        color: Tuple[int, int, int] = (114, 114, 114),
    ) -> Tuple[np.ndarray, float, Tuple[float, float]]:
        """Resize and pad image while preserving aspect ratio."""
        shape = img.shape[:2]  # (h, w)
        r = min(new_shape[1] / shape[0], new_shape[0] / shape[1])
        new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
        dw = (new_shape[0] - new_unpad[0]) / 2.0
        dh = (new_shape[1] - new_unpad[1]) / 2.0
        if shape[::-1] != new_unpad:
            img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
        return img, r, (dw, dh)

    def detect(self, image: np.ndarray, frame_idx: int = 0, timestamp: float = 0.0) -> List[Detection]:
        t_start = time.monotonic()
        orig_h, orig_w = image.shape[:2]
        ncnn = self._ncnn

        pad_img, ratio, (dw, dh) = self._letterbox(image, (self.imgsz, self.imgsz))
        pad_img = np.ascontiguousarray(pad_img)

        mat_in = ncnn.Mat.from_pixels(
            pad_img,
            ncnn.Mat.PixelType.PIXEL_BGR2RGB,
            self.imgsz,
            self.imgsz,
        )
        mat_in.substract_mean_normalize([], [1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0])

        ex = self.net.create_extractor()
        ex.input("in0", mat_in)
        _, mat_out = ex.extract("out0")
        raw = np.array(mat_out, copy=False)

        if raw.size == 0:
            self.last_inference_ms = (time.monotonic() - t_start) * 1000.0
            return []

        # End-to-end [N, 6] head: (x1, y1, x2, y2, conf, cls_id)
        if raw.ndim == 2 and raw.shape[1] == 6:
            return self._postprocess_end2end(raw, ratio, dw, dh, orig_w, orig_h, frame_idx, timestamp, t_start)

        # Standard raw YOLO head: [84, N_anchors] -> [N_anchors, 84]
        out = raw.T if (raw.ndim == 2 and raw.shape[0] < raw.shape[1]) else raw
        boxes = out[:, :4]
        person_scores = out[:, 4]

        mask = person_scores >= self.confidence_threshold
        if not np.any(mask):
            self.last_inference_ms = (time.monotonic() - t_start) * 1000.0
            return []

        valid_boxes = boxes[mask]
        valid_scores = person_scores[mask]

        cx = valid_boxes[:, 0]
        cy = valid_boxes[:, 1]
        w = valid_boxes[:, 2]
        h = valid_boxes[:, 3]

        x1 = np.clip((cx - w / 2.0 - dw) / ratio, 0, orig_w)
        y1 = np.clip((cy - h / 2.0 - dh) / ratio, 0, orig_h)
        x2 = np.clip((cx + w / 2.0 - dw) / ratio, 0, orig_w)
        y2 = np.clip((cy + h / 2.0 - dh) / ratio, 0, orig_h)

        box_w = x2 - x1
        box_h = y2 - y1
        nms_boxes = [[int(x1[i]), int(y1[i]), int(box_w[i]), int(box_h[i])] for i in range(len(valid_scores))]

        indices = cv2.dnn.NMSBoxes(
            nms_boxes,
            valid_scores.tolist(),
            self.confidence_threshold,
            self.nms_threshold,
        )

        detections: List[Detection] = []
        for i in indices:
            idx = i[0] if isinstance(i, (list, np.ndarray)) else i
            detections.append(
                Detection(
                    bbox=BoundingBox(
                        xmin=float(x1[idx]),
                        ymin=float(y1[idx]),
                        xmax=float(x2[idx]),
                        ymax=float(y2[idx]),
                        confidence=float(valid_scores[idx]),
                        class_id=0,
                        class_name="person",
                    ),
                    frame_idx=frame_idx,
                    timestamp=timestamp,
                )
            )

        self.last_inference_ms = (time.monotonic() - t_start) * 1000.0
        return detections

    def _postprocess_end2end(
        self,
        preds: np.ndarray,
        ratio: float,
        dw: float,
        dh: float,
        orig_w: int,
        orig_h: int,
        frame_idx: int,
        timestamp: float,
        t_start: float,
    ) -> List[Detection]:
        mask = (preds[:, 4] >= self.confidence_threshold) & (preds[:, 5].astype(int) == 0)
        if not np.any(mask):
            self.last_inference_ms = (time.monotonic() - t_start) * 1000.0
            return []

        valid = preds[mask]
        x1 = np.clip((valid[:, 0] - dw) / ratio, 0, orig_w)
        y1 = np.clip((valid[:, 1] - dh) / ratio, 0, orig_h)
        x2 = np.clip((valid[:, 2] - dw) / ratio, 0, orig_w)
        y2 = np.clip((valid[:, 3] - dh) / ratio, 0, orig_h)
        confs = valid[:, 4]

        detections: List[Detection] = []
        for i in range(len(valid)):
            detections.append(
                Detection(
                    bbox=BoundingBox(
                        xmin=float(x1[i]),
                        ymin=float(y1[i]),
                        xmax=float(x2[i]),
                        ymax=float(y2[i]),
                        confidence=float(confs[i]),
                        class_id=0,
                        class_name="person",
                    ),
                    frame_idx=frame_idx,
                    timestamp=timestamp,
                )
            )

        self.last_inference_ms = (time.monotonic() - t_start) * 1000.0
        return detections
