"""Test scenes drawn with cv2. Run this file to (re)write tests/data/*.png.

    uv run python tests/scenes.py
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

W, H = 320, 240
DATA = Path(__file__).parent / "data"


def hsv_to_bgr(h: int, s: int, v: int) -> tuple[int, int, int]:
    px = cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0]
    return tuple(int(c) for c in px)


def background() -> np.ndarray:
    img = np.full((H, W, 3), (30, 28, 26), np.uint8)
    cv2.rectangle(img, (130, 50), (190, 190), (12, 12, 12), -1)  # lamp housing
    noise = np.random.default_rng(0).integers(0, 8, img.shape, dtype=np.uint8)
    return cv2.add(img, noise)


# radius 28: min_area_frac 0.02 needs r >= 22 at 320x240; the real lamp at the wait is r ~30-45.
def lamp(color_bgr, center=(160, 90), radius=28, core=True) -> np.ndarray:
    img = background()
    cv2.circle(img, center, radius, color_bgr, -1, lineType=cv2.LINE_AA)
    if core:  # lit lamps go near-white in the middle
        cv2.circle(img, center, max(2, radius // 3), (225, 225, 255), -1, lineType=cv2.LINE_AA)
    return img


def red_lamp() -> np.ndarray:
    return lamp(hsv_to_bgr(2, 220, 250))


def red_lamp_wrap() -> np.ndarray:
    return lamp(hsv_to_bgr(175, 220, 250))  # hue 175 = 350 deg: the upper red range


def green_lamp() -> np.ndarray:
    return lamp(hsv_to_bgr(60, 220, 245), center=(160, 150))


def no_lamp() -> np.ndarray:
    return background()


def red_bar() -> np.ndarray:
    """Bright red but not round (a red sticker / cable): must be none."""
    img = background()
    cv2.rectangle(img, (40, 200), (280, 215), hsv_to_bgr(2, 230, 250), -1)
    return img


def dim_red_circle() -> np.ndarray:
    """Round and red but unlit (V about 110): must be none."""
    return lamp(hsv_to_bgr(2, 200, 110), core=False)


SAMPLES = {
    "red_lamp": red_lamp,
    "green_lamp": green_lamp,
    "no_lamp": no_lamp,
    "red_bar": red_bar,
    "dim_red_circle": dim_red_circle,
}
EXPECTED = {"red_lamp": "red", "green_lamp": "green", "no_lamp": "none",
            "red_bar": "none", "dim_red_circle": "none"}


def write_samples() -> list[Path]:
    DATA.mkdir(exist_ok=True)
    out = []
    for name, fn in SAMPLES.items():
        p = DATA / f"{name}.png"
        cv2.imwrite(str(p), fn())
        out.append(p)
    return out


if __name__ == "__main__":
    for p in write_samples():
        print(p)
