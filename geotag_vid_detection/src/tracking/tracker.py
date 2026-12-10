"""
Lightweight Multi-Object Tracker (MOT)
Tracks detected persons across consecutive frames to smooth pixel jitter
and assign persistent track IDs.
"""

from typing import List, Dict, Optional, Tuple
import numpy as np
from ..core.types import Detection, BoundingBox


def compute_iou(box1: BoundingBox, box2: BoundingBox) -> float:
    """Computes Intersection over Union (IoU) between two bounding boxes."""
    x1 = max(box1.xmin, box2.xmin)
    y1 = max(box1.ymin, box2.ymin)
    x2 = min(box1.xmax, box2.xmax)
    y2 = min(box1.ymax, box2.ymax)

    inter_w = max(0.0, x2 - x1)
    inter_h = max(0.0, y2 - y1)
    inter_area = inter_w * inter_h

    area1 = max(0.0, box1.width * box1.height)
    area2 = max(0.0, box2.width * box2.height)
    union_area = area1 + area2 - inter_area

    if union_area <= 0:
        return 0.0
    return inter_area / union_area


class TrackState:
    """Represents a single active person track across frames."""

    def __init__(self, track_id: int, initial_detection: Detection, anchor_mode: str = "bottom_center"):
        self.track_id = track_id
        self.history: List[Detection] = [initial_detection]
        self.last_frame_idx = initial_detection.frame_idx
        self.missed_frames = 0
        self.is_confirmed = False
        self.anchor_mode = anchor_mode

        # Smoothed anchor coordinates (u, v) using Exponential Moving Average (EMA)
        self.smooth_u, self.smooth_v = self._anchor_from_det(initial_detection)

    def _anchor_from_det(self, detection: Detection) -> Tuple[float, float]:
        if self.anchor_mode == "center":
            return detection.bbox.center
        return detection.bbox.bottom_center

    def update(self, detection: Detection, alpha: float = 0.4):
        detection.track_id = self.track_id
        self.history.append(detection)
        self.last_frame_idx = detection.frame_idx
        self.missed_frames = 0

        # Update smoothed anchor position
        raw_u, raw_v = self._anchor_from_det(detection)
        self.smooth_u = alpha * raw_u + (1.0 - alpha) * self.smooth_u
        self.smooth_v = alpha * raw_v + (1.0 - alpha) * self.smooth_v

    @property
    def current_bbox(self) -> BoundingBox:
        return self.history[-1].bbox

    @property
    def total_frames(self) -> int:
        return len(self.history)


class MultiObjectTracker:
    """
    Lightweight, fast IoU + distance tracker optimized for Raspberry Pi 5.
    Maintains persistent IDs across frames.
    """

    def __init__(
        self,
        iou_threshold: float = 0.25,
        max_missed_frames: int = 15,
        min_hits_to_confirm: int = 4,
        anchor_mode: str = "bottom_center",
    ):
        if anchor_mode not in ("bottom_center", "center"):
            raise ValueError("anchor_mode must be 'bottom_center' or 'center'")
        self.iou_threshold = iou_threshold
        self.max_missed_frames = max_missed_frames
        self.min_hits_to_confirm = min_hits_to_confirm
        self.anchor_mode = anchor_mode

        self.next_track_id = 1
        self.active_tracks: Dict[int, TrackState] = {}

    def update(self, detections: List[Detection], frame_idx: int) -> List[TrackState]:
        """
        Associates current frame detections with existing tracks.
        Returns the list of active confirmed tracks.
        """
        # If no active tracks, initialize all detections as new tracks
        if not self.active_tracks:
            for det in detections:
                t = TrackState(self.next_track_id, det, anchor_mode=self.anchor_mode)
                det.track_id = self.next_track_id
                self.active_tracks[self.next_track_id] = t
                self.next_track_id += 1
            return []

        # Build IoU cost matrix
        track_ids = list(self.active_tracks.keys())
        cost_matrix = np.zeros((len(track_ids), len(detections)), dtype=np.float32)

        for i, tid in enumerate(track_ids):
            track_box = self.active_tracks[tid].current_bbox
            for j, det in enumerate(detections):
                cost_matrix[i, j] = compute_iou(track_box, det.bbox)

        # Greedy bipartite matching
        matched_tracks = set()
        matched_dets = set()

        if len(track_ids) > 0 and len(detections) > 0:
            while True:
                max_val = np.max(cost_matrix)
                if max_val < self.iou_threshold:
                    break

                i, j = np.unravel_index(np.argmax(cost_matrix), cost_matrix.shape)
                cost_matrix[i, :] = -1.0
                cost_matrix[:, j] = -1.0

                tid = track_ids[i]
                self.active_tracks[tid].update(detections[j])
                matched_tracks.add(tid)
                matched_dets.add(j)

        # Handle unmatched detections (new tracks)
        for j, det in enumerate(detections):
            if j not in matched_dets:
                t = TrackState(self.next_track_id, det, anchor_mode=self.anchor_mode)
                det.track_id = self.next_track_id
                self.active_tracks[self.next_track_id] = t
                self.next_track_id += 1

        # Handle unmatched tracks (increase missed count)
        to_delete = []
        for tid, track in self.active_tracks.items():
            if tid not in matched_tracks:
                track.missed_frames += 1
                if track.missed_frames > self.max_missed_frames:
                    to_delete.append(tid)

        for tid in to_delete:
            del self.active_tracks[tid]

        # Filter confirmed tracks (only emit tracks matched in the current frame)
        confirmed = []
        for track in self.active_tracks.values():
            if track.total_frames >= self.min_hits_to_confirm:
                track.is_confirmed = True
                if track.missed_frames == 0:
                    confirmed.append(track)

        return confirmed
