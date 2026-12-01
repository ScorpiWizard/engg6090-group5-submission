"""Traffic light state from one BGR frame. Pure functions, no I/O.

Pipeline: blur -> HSV -> colour masks (red = two hue ranges, it wraps at 180)
-> open/close -> external contours -> keep blobs that are big enough (not too big),
round enough, not box-shaped, bright enough and not touching the frame/ROI edge
-> the larger valid blob's colour wins.

Per-frame and honest: no smoothing here. conf says how lamp-like the winning blob
is (see detect_light); the Debouncer below and robotd/g5-run do the temporal part.

Defaults are a starting point for a lit lamp at 320x240 with fixed exposure.
Tune them on real arena frames (g5-vision --once --save-frame f.png).
"""

from __future__ import annotations

import math
from collections import Counter, deque
from dataclasses import dataclass

import cv2
import numpy as np

HueRange = tuple[int, int]  # inclusive, OpenCV hue units (0..179)


@dataclass(frozen=True)
class LightConfig:
    # red wraps around 0/180. 110-135: the real ball lamp's red reads BLUE-VIOLET on this
    # camera (H 117-126, S 70-103, V 254, white core; runs 20261127-225546 / -230142).
    # Any non-green lamp blob = red = STOP (the safe side).
    red_hues: tuple[HueRange, ...] = ((0, 10), (110, 135), (160, 179))
    # 33..85: the real lamp green reads lime (H 35-41, S 210-254). The small yellow-green
    # ball (H 33-40) is dropped by min_area_frac; teal label / glare (87-90) stays out.
    # 20..32 added: close up (red-light stop spot) the lamp centre over-exposes to YELLOW
    # (H 25-32, S ~253, V ~225) inside a lime ring (photo light-photos-20261127/green-*.jpg).
    green_hues: tuple[HueRange, ...] = ((20, 85),)
    # A green blob must have >= green_core_min_share of its coloured pixels in these hues
    # (the lime ring): keeps yellow objects (older runs: H 20-32 strays up to 0.65) out.
    green_core_hues: tuple[HueRange, ...] = ((33, 85),)
    green_core_min_share: float = 0.10
    s_min: int = 60  # min saturation for a pixel to count as coloured (lamp violet ring S 70-103)
    v_min: int = 150  # min brightness: a lit lamp, not a red object
    blob_mean_v_min: float = 150.0  # mean V over the whole blob (lamp green: 163-211)
    # of the frame: 1152 px at 320x180 (r ~19 px). The lamp at the wait is 3000-10000 px;
    # every false blob in the 7.5k frames of 2026-11-27 was smaller.
    min_area_frac: float = 0.02
    max_area_frac: float = 0.25
    min_circularity: float = 0.60  # 4*pi*A/P^2; 1.0 = circle. Lamp low in its hole: 0.62-0.76
    max_extent: float = 0.85  # area / bbox area: disc ~0.6-0.79, filled square/label ~0.9-1.0
    # Blobs touching the frame/ROI edge (cut off: shape unknown). reject_edge = True drops
    # them unless edge_fit_iou > 0 and their visible part fits a circle: a circle fitted to
    # the contour away from the edge, clipped to the frame, overlaps the blob by >= this
    # IoU (230142-auto: the lamp hole is at the left frame edge). Blobs touching the bottom
    # edge or two edges (a corner) are always dropped. 0 = drop every edge blob.
    reject_edge: bool = True
    edge_margin_px: int = 1  # "touches" = within this many px of the edge
    edge_fit_iou: float = 0.85
    edge_min_visible: float = 0.40  # of the fitted circle's area inside the frame
    green_edge_fit_iou: float = 0.80  # edge_fit_iou for green blobs (close lamp at left edge: 0.826)
    red_wins_quality: float = 0.5  # a red blob of this quality wins over a bigger green blob (safety: never lose a red)
    debounce_n: int = 3  # publisher: a state needs n of the last m frames (n = m = 1: per-frame)
    debounce_m: int = 5
    blur_ksize: int = 5  # Gaussian blur kernel (odd), 0 = off
    open_ksize: int = 3  # removes speckle
    close_ksize: int = 5  # fills small gaps (e.g. a white-hot core)
    split_ksize: int = 7  # RED only: a blob failing min_circularity is opened alone with this, 0 = off

    @classmethod
    def from_dict(cls, table) -> "LightConfig":
        """From a robot.toml [light] table: known field names override the defaults,
        unknown keys and bad values are ignored. (g5vision.config.load_config().light
        does this for the whole file.)"""
        from .config import dataclass_from

        return dataclass_from(cls, table)


@dataclass(frozen=True)
class LightResult:
    state: str  # "red" | "green" | "none"
    conf: float  # 0..1; 0.0 when state is "none"
    bbox: tuple[int, int, int, int] | None = None  # (x, y, w, h) in pixels


# conf: the level of each blob feature that counts as a fully lamp-like blob.
GOOD_CIRCULARITY = 0.85  # pixel discs of r >= 10 px measure 0.83-0.87
GOOD_MEAN_V = 245.0
GOOD_MEAN_S = 200.0  # over the coloured pixels of the blob (the white core is left out)
GOOD_AREA_FRAC = 0.002  # ~115 px at 320x180 (r ~6 px)
CONF_FLOOR = 0.2  # a feature exactly at its threshold still scores this


@dataclass(frozen=True)
class _Blob:
    area: float
    circularity: float
    mean_v: float
    mean_s: float
    bbox: tuple[int, int, int, int]


def _score(x: float, lo: float, hi: float) -> float:
    if hi <= lo:
        return 1.0
    return CONF_FLOOR + (1.0 - CONF_FLOOR) * min(1.0, max(0.0, (x - lo) / (hi - lo)))


def blob_quality(b: _Blob, frame_area: int, cfg: LightConfig) -> float:
    """0.2..1: geometric mean of circularity, mean V, mean S and area scores, each
    linear from its threshold (0.2) to its GOOD_* level (1.0)."""
    min_area = cfg.min_area_frac * frame_area
    q = (
        _score(b.circularity, cfg.min_circularity, GOOD_CIRCULARITY)
        * _score(b.mean_v, cfg.blob_mean_v_min, GOOD_MEAN_V)
        * _score(b.mean_s, cfg.s_min, GOOD_MEAN_S)
        * _score(b.area, min_area, max(min_area, GOOD_AREA_FRAC * frame_area))
    )
    return q ** 0.25


def _hue_mask(hsv: np.ndarray, hues: tuple[HueRange, ...], cfg: LightConfig) -> np.ndarray:
    mask = None
    for lo, hi in hues:
        m = cv2.inRange(hsv, (lo, cfg.s_min, cfg.v_min), (hi, 255, 255))
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    return mask


def _edge_circle_iou(c: np.ndarray, filled: np.ndarray, e: int, max_r: float) -> tuple[float, float]:
    """(IoU, visible fraction) of the blob vs a circle fitted (least squares) to its contour
    points away from the frame edge. (0, 0) when the fit is impossible or too big."""
    fh, fw = filled.shape[:2]
    p = c.reshape(-1, 2).astype(np.float64)
    m = e + 1
    keep = (p[:, 0] > m) & (p[:, 0] < fw - 1 - m) & (p[:, 1] > m) & (p[:, 1] < fh - 1 - m)
    p = p[keep]
    if len(p) < 8:
        return 0.0, 0.0
    x, y = p[:, 0], p[:, 1]
    a = np.column_stack([x, y, np.ones_like(x)])
    sol, *_ = np.linalg.lstsq(a, x * x + y * y, rcond=None)
    cx, cy = sol[0] / 2, sol[1] / 2
    r2 = sol[2] + cx * cx + cy * cy
    if r2 <= 1 or math.sqrt(r2) > max_r:
        return 0.0, 0.0
    r = math.sqrt(r2)
    circ = np.zeros_like(filled)
    cv2.circle(circ, (int(round(cx)), int(round(cy))), int(round(r)), 255, -1)
    inter = cv2.countNonZero(cv2.bitwise_and(circ, filled))
    union = cv2.countNonZero(cv2.bitwise_or(circ, filled))
    visible = cv2.countNonZero(circ) / (math.pi * r2)
    return (inter / union if union else 0.0), visible


def _blob_from_contour(c, mask, colour, v, s, cfg: LightConfig, split: bool = True,
                       edge_iou: float | None = None, core: np.ndarray | None = None) -> _Blob | None:
    fh, fw = mask.shape[:2]
    frame_area = fh * fw
    e = max(0, cfg.edge_margin_px)
    area = cv2.contourArea(c)
    if not (cfg.min_area_frac * frame_area <= area <= cfg.max_area_frac * frame_area):
        return None
    perim = cv2.arcLength(c, True)
    circ = 4 * math.pi * area / (perim * perim) if perim > 0 else 0.0
    if circ < cfg.min_circularity:
        # A lamp merged with a thin lit strip (225546: the violet-lit rim of its wall hole)
        # is not round as a whole: open this blob alone with a bigger kernel to cut thin
        # attachments, then judge its largest piece by the same rules (once).
        # Red only (safe side): a green must be round as seen (team decision 2026-11-27).
        if not split or cfg.split_ksize <= 1:
            return None
        own = np.zeros_like(mask)
        cv2.drawContours(own, [c], -1, 255, thickness=cv2.FILLED)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.split_ksize,) * 2)
        own = cv2.morphologyEx(own, cv2.MORPH_OPEN, k)
        pieces, _ = cv2.findContours(own, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not pieces:
            return None
        return _blob_from_contour(max(pieces, key=cv2.contourArea), mask, colour, v, s, cfg, False, edge_iou, core)
    x, y, w, h = cv2.boundingRect(c)
    if area > cfg.max_extent * w * h:
        return None
    filled = np.zeros_like(mask)
    cv2.drawContours(filled, [c], -1, 255, thickness=cv2.FILLED)
    sides = (x <= e, y <= e, x + w >= fw - e, y + h >= fh - e)  # left, top, right, bottom
    if cfg.reject_edge and any(sides):
        # Bottom edge (floor, things close to the camera) or a corner: always dropped
        # (2026-11-27 false greens: glare / a green object filling a corner).
        need_iou = cfg.edge_fit_iou if edge_iou is None else edge_iou
        if cfg.edge_fit_iou <= 0 or need_iou <= 0 or sides[3] or sum(sides) > 1:
            return None
        max_r = math.sqrt(cfg.max_area_frac * frame_area / math.pi)
        iou, visible = _edge_circle_iou(c, filled, e, max_r)
        if iou < need_iou or visible < cfg.edge_min_visible:
            return None
        circ = min(circ, iou)  # conf: roundness of the visible part
    mean_v = float(cv2.mean(v, mask=filled)[0])  # includes a white core
    if mean_v < cfg.blob_mean_v_min:
        return None
    ring = cv2.bitwise_and(filled, colour)
    if core is not None:
        n_col = cv2.countNonZero(ring)
        if n_col == 0 or cv2.countNonZero(cv2.bitwise_and(filled, core)) < cfg.green_core_min_share * n_col:
            return None
    mean_s = float(cv2.mean(s, mask=ring)[0]) if cv2.countNonZero(ring) else 0.0
    return _Blob(area, circ, mean_v, mean_s, (int(x), int(y), int(w), int(h)))


def _best_blob(mask: np.ndarray, v: np.ndarray, s: np.ndarray, cfg: LightConfig, split: bool = False,
               edge_iou: float | None = None, core: np.ndarray | None = None) -> _Blob | None:
    colour = mask
    if cfg.open_ksize > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.open_ksize,) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    if cfg.close_ksize > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.close_ksize,) * 2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    best: _Blob | None = None
    for c in contours:
        blob = _blob_from_contour(c, mask, colour, v, s, cfg, split, edge_iou, core)
        if blob is not None and (best is None or blob.area > best.area):
            best = blob
    return best


def detect_light(bgr: np.ndarray, cfg: LightConfig = LightConfig()) -> LightResult:
    """Classify the traffic light in a BGR uint8 frame as red, green or none.

    conf = blob_quality (0.2..1, geometric mean of circularity, mean V, mean S
    and area scores) x the winner's share of blob area when both colours show
    valid blobs. Per frame: no history.
    """
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError("detect_light expects an H x W x 3 BGR array")
    img = cv2.GaussianBlur(bgr, (cfg.blur_ksize,) * 2, 0) if cfg.blur_ksize > 1 else bgr
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    s, v = hsv[:, :, 1], hsv[:, :, 2]
    blobs = {
        "red": _best_blob(_hue_mask(hsv, cfg.red_hues, cfg), v, s, cfg, split=True),
        "green": _best_blob(_hue_mask(hsv, cfg.green_hues, cfg), v, s, cfg, split=True,
                            edge_iou=cfg.green_edge_fit_iou,
                            core=_hue_mask(hsv, cfg.green_core_hues, cfg)),  # 2026-11-27: close up the lit hole rim merges with the lime lamp (circ 0.23); split like red. Replay: lamp greens 0.67-0.84, stray greens <= 0.57 (cam_green_conf 0.6)
    }
    valid = {k: b for k, b in blobs.items() if b is not None}
    if not valid:
        return LightResult("none", 0.0, None)
    state, blob = max(valid.items(), key=lambda kv: kv[1].area)
    share = blob.area / sum(b.area for b in valid.values())
    conf = blob_quality(blob, bgr.shape[0] * bgr.shape[1], cfg) * share
    if state == "green" and "red" in valid:
        # safety (2026-11-27): a good red lamp blob is never out-voted by a bigger greenish blob
        rq = blob_quality(valid["red"], bgr.shape[0] * bgr.shape[1], cfg)
        if rq >= cfg.red_wins_quality:
            return LightResult("red", round(rq, 3), valid["red"].bbox)
    return LightResult(state, round(conf, 3), blob.bbox)


class Debouncer:
    """Report a state only once it holds n of the last m frames (default 3 of 5).

    Until some state reaches n, the last reported state is kept (starts at "none").
    conf = sum of the matching frames' conf / m, so a shaky 3-of-5 reads lower.
    """

    def __init__(self, n: int = 3, m: int = 5, initial: str = "none") -> None:
        if not 1 <= n <= m:
            raise ValueError("need 1 <= n <= m")
        self.n, self.m = n, m
        self.state = initial
        self._hist: deque[tuple[str, float]] = deque(maxlen=m)

    def update(self, state: str, conf: float = 1.0) -> tuple[str, float]:
        self._hist.append((state, conf))
        counts = Counter(s for s, _ in self._hist)
        top, count = counts.most_common(1)[0]
        if count >= self.n:
            self.state = top
        conf_out = sum(c for s, c in self._hist if s == self.state) / self.m
        return self.state, round(conf_out, 3)

    def reset(self, initial: str = "none") -> None:
        self._hist.clear()
        self.state = initial
