from __future__ import annotations

from dataclasses import dataclass
import importlib.util
from pathlib import Path
from types import ModuleType
from typing import Dict, List

import cv2
import numpy as np


@dataclass
class VisionMetrics:
    total_droplets: int
    single_count: int
    single_rate: float
    avg_diameter_px: float
    avg_diameter_um: float
    active_droplets: int


@dataclass
class VisionFrameResult:
    metrics: VisionMetrics
    annotated_frame: np.ndarray
    edge_frame: np.ndarray


class KalmanTrack:
    def __init__(self, track_id: int, x: float, y: float, radius: float) -> None:
        self.id = track_id
        self.radius = float(radius)
        self.unmatched_frames = 0
        self.active = True
        self.hits = 1
        self.position = np.array([x, y], dtype=np.float32)

        self.kf = cv2.KalmanFilter(4, 2)
        self.kf.transitionMatrix = np.array(
            [[1, 0, 1, 0], [0, 1, 0, 1], [0, 0, 1, 0], [0, 0, 0, 1]],
            dtype=np.float32,
        )
        self.kf.measurementMatrix = np.array(
            [[1, 0, 0, 0], [0, 1, 0, 0]],
            dtype=np.float32,
        )
        self.kf.processNoiseCov = np.eye(4, dtype=np.float32) * 0.01
        self.kf.measurementNoiseCov = np.eye(2, dtype=np.float32) * 0.2
        self.kf.errorCovPost = np.eye(4, dtype=np.float32)
        self.kf.statePost = np.array([[x], [y], [0], [0]], dtype=np.float32)

    def predict(self) -> np.ndarray:
        pred = self.kf.predict()
        self.position = np.array([float(pred[0]), float(pred[1])], dtype=np.float32)
        return self.position

    def correct(self, x: float, y: float, radius: float) -> None:
        meas = np.array([[x], [y]], dtype=np.float32)
        self.kf.correct(meas)
        self.position = np.array([x, y], dtype=np.float32)
        self.radius = float(radius)
        self.unmatched_frames = 0
        self.hits += 1


class KalmanDropletTracker:
    def __init__(self, distance_threshold: float = 90.0, max_unmatched_frames: int = 6) -> None:
        self.distance_threshold = float(distance_threshold)
        self.max_unmatched_frames = int(max_unmatched_frames)
        self.tracks: List[KalmanTrack] = []
        self.next_id = 1

    def update(
        self,
        detections: List[np.ndarray],
        radii: List[float],
    ) -> List[KalmanTrack]:
        detections = [np.array(d, dtype=np.float32) for d in detections]

        active_indices = [i for i, t in enumerate(self.tracks) if t.active]
        predictions = {idx: self.tracks[idx].predict() for idx in active_indices}

        det_used = set()
        track_used = set()

        for det_idx, det in enumerate(detections):
            best_idx = None
            best_dist = self.distance_threshold
            for t_idx in active_indices:
                if t_idx in track_used:
                    continue
                dist = float(np.linalg.norm(det - predictions[t_idx]))
                if dist < best_dist:
                    best_dist = dist
                    best_idx = t_idx
            if best_idx is not None:
                self.tracks[best_idx].correct(
                    float(det[0]),
                    float(det[1]),
                    float(radii[det_idx]) if det_idx < len(radii) else self.tracks[best_idx].radius,
                )
                det_used.add(det_idx)
                track_used.add(best_idx)

        for t_idx in active_indices:
            if t_idx in track_used:
                continue
            tr = self.tracks[t_idx]
            tr.unmatched_frames += 1
            if tr.unmatched_frames > self.max_unmatched_frames:
                tr.active = False

        for det_idx, det in enumerate(detections):
            if det_idx in det_used:
                continue
            radius = float(radii[det_idx]) if det_idx < len(radii) else 20.0
            self.tracks.append(KalmanTrack(self.next_id, float(det[0]), float(det[1]), radius))
            self.next_id += 1

        return [t for t in self.tracks if t.active]

    def reset(self) -> None:
        self.tracks = []
        self.next_id = 1


def _load_module_from_file(file_path: Path, module_name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(module_name, file_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载模块: {file_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class DropletVisionEngine:
    """
    Reuses detection/bead algorithms from the existing 4 scripts and
    adds Kalman tracking + cumulative metrics.
    """

    def __init__(self, project_dir: Path) -> None:
        self.project_dir = project_dir
        self.tracker = KalmanDropletTracker()
        self.min_confirm_hits = 2
        self._load_algorithms()
        self.droplet_diameter_px: Dict[int, float] = {}
        self.droplet_max_beads: Dict[int, int] = {}

    def _discover_algorithm_file(self, candidates: List[str]) -> Path | None:
        # Priority: current project -> parent -> sibling reference folders.
        search_dirs: List[Path] = [self.project_dir, self.project_dir.parent]
        try:
            for p in self.project_dir.parent.iterdir():
                if p.is_dir() and p not in search_dirs:
                    if ("pid" in p.name.lower()) or ("反馈" in p.name) or ("参考" in p.name):
                        search_dirs.append(p)
        except Exception:
            pass

        for d in search_dirs:
            for name in candidates:
                p = d / name
                if p.exists() and p.is_file():
                    return p

        fuzzy_patterns = [
            "droplet_tracking_and_counting*.py",
            "droplet_tracking_connected*.py",
        ]
        for d in search_dirs:
            for pattern in fuzzy_patterns:
                for p in sorted(d.glob(pattern)):
                    if p.is_file():
                        return p
        return None

    def _load_algorithms(self) -> None:
        candidates = [
            "droplet_tracking_and_counting(2)(1).py",
            "droplet_tracking_and_counting(2).py",
            "droplet_tracking_connected_40mum(1).py",
        ]
        selected = self._discover_algorithm_file(candidates)
        if selected is None:
            raise RuntimeError("未找到液滴识别算法文件")

        module = _load_module_from_file(selected, "droplet_alg_runtime")
        self.detect_droplets = getattr(module, "detect_hollow_circle_centroids", None)
        self.detect_beads = getattr(module, "detect_beads_in_droplet", None)
        if self.detect_droplets is None or self.detect_beads is None:
            raise RuntimeError(f"{selected.name} 中缺少可复用的检测函数")

    def _crop_roi(self, frame: np.ndarray) -> np.ndarray:
        h, w = frame.shape[:2]
        x0 = int(w / 3)
        x1 = int(w * 5 / 7)
        return frame[:, x0:x1]

    @staticmethod
    def _draw_top_right_text(img: np.ndarray, lines: List[str]) -> None:
        h, w = img.shape[:2]
        _ = h
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 0.46
        thickness = 1
        line_h = 18
        pad_x = 8
        pad_y = 6
        margin = 8

        text_w = 0
        for line in lines:
            (lw, _), _ = cv2.getTextSize(line, font, font_scale, thickness)
            text_w = max(text_w, lw)

        panel_w = text_w + pad_x * 2
        panel_h = line_h * len(lines) + pad_y * 2
        x2 = w - margin
        x1 = max(0, x2 - panel_w)
        y1 = margin
        y2 = min(img.shape[0] - margin, y1 + panel_h)

        overlay = img.copy()
        cv2.rectangle(overlay, (x1, y1), (x2, y2), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.30, img, 0.70, 0, img)

        y = y1 + pad_y + 14
        for line in lines:
            cv2.putText(img, line, (x1 + pad_x, y), font, font_scale, (0, 255, 255), thickness)
            y += line_h

    def process_frame(self, frame: np.ndarray, pixel_to_um: float) -> VisionFrameResult:
        roi = self._crop_roi(frame)
        if len(roi.shape) == 3:
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        else:
            gray = roi.copy()

        detections, radii, edge = self.detect_droplets(
            gray,
            min_radius=18,
            max_radius=32,
            min_dist_between_centers=40,
            circularity_threshold=0.15,
            use_contour_method=True,
        )
        active_tracks = self.tracker.update(detections, radii)

        norm_u8 = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
        blur = cv2.GaussianBlur(norm_u8, (5, 5), 0)
        _, bead_binary = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

        vis = roi.copy()
        if len(vis.shape) == 2:
            vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)

        for tr in active_tracks:
            cx, cy = int(round(tr.position[0])), int(round(tr.position[1]))
            rad = max(10, int(round(tr.radius)))
            bead_radius = max(12, int(rad * 1.8))
            beads = self.detect_beads(
                np.array([float(cx), float(cy)], dtype=np.float32),
                bead_binary,
                droplet_radius=bead_radius,
                min_area=80,
                max_area=1200,
            )
            bead_count = len(beads)

            # Count only confirmed tracks to avoid fake counting when no real droplets pass through.
            if tr.hits >= self.min_confirm_hits:
                prev_max = self.droplet_max_beads.get(tr.id, 0)
                if bead_count > prev_max:
                    self.droplet_max_beads[tr.id] = bead_count
                elif tr.id not in self.droplet_max_beads:
                    self.droplet_max_beads[tr.id] = bead_count

                if tr.id not in self.droplet_diameter_px:
                    self.droplet_diameter_px[tr.id] = float(rad * 2)

            cv2.circle(vis, (cx, cy), rad, (255, 0, 0), 2)
            cv2.circle(vis, (cx, cy), 3, (0, 255, 0), -1)
            bead_show = self.droplet_max_beads.get(tr.id, bead_count)
            status = "OK" if tr.hits >= self.min_confirm_hits else "PENDING"
            cv2.putText(
                vis,
                f"D{tr.id} B:{bead_show} {status}",
                (cx + 10, cy - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                1,
            )

        total_droplets = len(self.droplet_diameter_px)
        single_count = sum(1 for c in self.droplet_max_beads.values() if c >= 1)
        avg_diameter_px = (
            float(sum(self.droplet_diameter_px.values()) / total_droplets)
            if total_droplets > 0
            else 0.0
        )
        avg_diameter_um = avg_diameter_px * float(pixel_to_um)
        single_rate = (single_count / total_droplets * 100.0) if total_droplets > 0 else 0.0

        metrics = VisionMetrics(
            total_droplets=total_droplets,
            single_count=single_count,
            single_rate=single_rate,
            avg_diameter_px=avg_diameter_px,
            avg_diameter_um=avg_diameter_um,
            active_droplets=len(active_tracks),
        )

        self._draw_top_right_text(
            vis,
            [
                f"N: {metrics.total_droplets}",
                f"A: {metrics.active_droplets}",
                f"S: {metrics.single_count}",
                f"Rate: {metrics.single_rate:.1f}%",
                f"D: {metrics.avg_diameter_um:.1f}um",
            ],
        )

        if len(edge.shape) == 2:
            edge_bgr = cv2.cvtColor(edge, cv2.COLOR_GRAY2BGR)
        else:
            edge_bgr = edge.copy()
        if edge_bgr.shape[:2] != vis.shape[:2]:
            edge_bgr = cv2.resize(edge_bgr, (vis.shape[1], vis.shape[0]))

        return VisionFrameResult(metrics=metrics, annotated_frame=vis, edge_frame=edge_bgr)

    def reset(self) -> None:
        self.tracker.reset()
        self.droplet_diameter_px = {}
        self.droplet_max_beads = {}
