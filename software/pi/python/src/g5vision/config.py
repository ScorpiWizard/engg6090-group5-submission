"""Robot config (robot.toml) for g5-vision: camera pose and intrinsics, detector
server, bottle and traffic-light thresholds. Standard library (tomllib) only.

Where it is read from (first hit wins):
  1. load_config(path) / g5-vision --config PATH
  2. $G5_ROBOT_TOML
  3. /opt/g5/config/robot.toml (the Pi install)
  4. <repo>/config/robot.toml (dev checkout)
  5. built-in defaults (a warning is logged; never raises)
An explicit path (1 or 2) that does not exist logs a warning and gives the
defaults; it does not fall through to 3/4.

Key names are tolerant (the file is shared with robotd and the panel; the
names robot-sw/config/robot.toml uses today are listed first):
  [camera] x_mm/y_mm/z_mm (or x/y/z, or position_mm=[x,y,z]), robot frame: origin
           on the floor under the axle midpoint, +X right, +Y forward, +Z up.
           roll_deg/pitch_deg/yaw_deg (or roll/pitch/yaw, or mount_rpy_deg=[r,p,y]).
           Signs follow robot.toml ("+ = counter-clockwise"): pitch + = camera looks UP
           (nose up), yaw + = looks LEFT, roll + = camera turned CCW seen from behind
           it (image content turns clockwise).
           rotate_deg | rotate | image_rotate (0/90/180/270, clockwise), flip_h |
           image_flip_h, flip_v | image_flip_v: applied to every frame, rotate first.
           hfov_deg/vfov_deg (or fov_deg=[h,v]; default 66 x 41, Camera Module 3, estimate)
           of the unrotated image. fx_px/fy_px/cx_px/cy_px (or fx/fy/cx/cy): pixels of
           the unrotated image at out_w x out_h (or output_size=[w,h], default 320x180);
           derived from the FOV when missing. bearing_offset_deg (0).
  [camera.light] or [light]: LightConfig field names. Hue lists may be flat
           ([0,10,160,179]) or pairs. ROI: roi_x/roi_y/roi_w/roi_h in px of the oriented
           out_w x out_h frame (w or h 0 = full frame), or roi=[x,y,w,h] fractions 0..1
           (also [camera] light_roi).
  [vision] detector_url, detector_timeout_ms | timeout_s, health_period_s, detector_model |
           model, min_conf, fresh_s, jpeg_quality. detector_prompt is NOT used: the
           server keeps its own fixed prompt (a ?prompt= change costs it ~0.3 s); only an
           explicit prompt = "..." key sends one. A URL host "detector-pc" (a Mac-only alias the
           Pi cannot resolve) is replaced by DETECTOR_PC_IP.
  [bottle] + [camera.bottle] (HSV fallback): BottleConfig field names (height_mm,
           stand_height_mm = top of the stand the bottle is on, 0 = floor); also
           radius_mm (-> diameter: also sets the close-up range, so use the real object's), hues=[lo,hi] + s_min/v_min (+ s_max/v_max) ->
           hsv_lower/hsv_upper, vision_fresh_ms -> vision fresh_s.
Unknown keys are ignored. A value of the wrong type is ignored with a warning.
"""

from __future__ import annotations

import dataclasses
import logging
import os
import tomllib
import urllib.parse
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

from .bottle import BottleConfig
from .traffic_light import LightConfig

log = logging.getLogger(__name__)

ENV_VAR = "G5_ROBOT_TOML"
SYSTEM_PATH = Path("/opt/g5/config/robot.toml")
REPO_PATH = Path(__file__).resolve().parents[4] / "config" / "robot.toml"  # robot-sw/config

DETECTOR_PC_IP = "192.0.2.10"  # detector-pc on Tailscale
Roi = tuple[float, float, float, float]


@dataclass(frozen=True)
class CameraConfig:
    x_mm: float = 0.0  # estimate: camera on the centre line
    y_mm: float = 100.0  # estimate: ahead of the axle
    z_mm: float = 150.0  # estimate: lens height above the floor
    roll_deg: float = 0.0  # + = CCW seen from behind the camera
    pitch_deg: float = 0.0  # + = looks UP (robot.toml convention)
    yaw_deg: float = 0.0  # + = looks LEFT
    rotate: int = 0  # 0/90/180/270 clockwise, applied before the flips
    flip_h: bool = False
    flip_v: bool = False
    fov_h_deg: float = 66.0  # unrotated image; Camera Module 3 standard lens, estimate
    fov_v_deg: float = 41.0
    fx: float | None = None  # px at output_size, unrotated image; None = from fov
    fy: float | None = None
    cx: float | None = None
    cy: float | None = None
    width: int = 320  # output_size (unrotated)
    height: int = 180
    bearing_offset_deg: float = 0.0  # added to every bearing (trim)


@dataclass(frozen=True)
class VisionConfig:
    detector_url: str = "http://192.0.2.10:8766"  # detector-pc over Tailscale; "" = no AI, HSV only
    timeout_s: float = 0.6
    health_period_s: float = 2.0
    model: str = ""  # "" = server default
    prompt: str = ""  # "" = server default
    min_conf: float = 0.25
    fresh_s: float = 0.5  # an AI result older than this is not used
    jpeg_quality: int = 80


@dataclass(frozen=True)
class RobotConfig:
    camera: CameraConfig = CameraConfig()
    vision: VisionConfig = VisionConfig()
    bottle: BottleConfig = BottleConfig()
    light: LightConfig = LightConfig()
    light_roi: Roi | None = None  # fractions of the oriented frame; None = whole frame
    path: str | None = None  # file actually read, None = defaults only
    sources: dict[str, str] = field(default_factory=dict, compare=False)  # "camera.pitch_deg" -> "file"|"default"


# --- value coercion ----------------------------------------------------------

def _tupleize(v: Any) -> Any:
    if isinstance(v, (list, tuple)):
        return tuple(_tupleize(x) for x in v)
    return v


def _coerce(v: Any, like: Any) -> Any:
    """Convert a TOML value to the type of the default 'like'. Raises on a bad type."""
    if isinstance(like, bool):
        if not isinstance(v, bool):
            raise TypeError(f"want bool, got {type(v).__name__}")
        return v
    if isinstance(like, int):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or int(v) != v:
            raise TypeError(f"want int, got {v!r}")
        return int(v)
    if isinstance(like, float) or like is None:  # None default = optional number (fx, cy, ...)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise TypeError(f"want number, got {v!r}")
        return float(v)
    if isinstance(like, str):
        if not isinstance(v, str):
            raise TypeError(f"want string, got {v!r}")
        return v
    if isinstance(like, tuple):
        if not isinstance(v, (list, tuple)):
            raise TypeError(f"want array, got {v!r}")
        return _tupleize(v)
    return _tupleize(v)


def dataclass_from(cls, table: Mapping[str, Any] | None, prefix: str = "",
                   sources: dict[str, str] | None = None):
    """Build a frozen config dataclass from a TOML table: matching field names
    override the defaults (coerced to the default's type), unknown keys and bad
    values are ignored (bad values with a warning)."""
    table = table if isinstance(table, Mapping) else {}
    kw = {}
    for f in dataclasses.fields(cls):
        default = f.default if f.default is not dataclasses.MISSING else None
        key = f"{prefix}{f.name}"
        if f.name in table:
            try:
                kw[f.name] = _coerce(table[f.name], default)
                if sources is not None:
                    sources[key] = "file"
                continue
            except (TypeError, ValueError) as e:
                log.warning("robot.toml %s = %r ignored (%s)", key, table[f.name], e)
        if sources is not None:
            sources[key] = "default"
    return cls(**kw)


# --- loading -----------------------------------------------------------------

def resolve_path(path: str | os.PathLike | None = None) -> tuple[Path | None, bool]:
    """-> (path to read or None, explicit). explicit = it came from the caller or the env."""
    if path:
        return Path(path), True
    env = os.environ.get(ENV_VAR)
    if env:
        return Path(env), True
    for p in (SYSTEM_PATH, REPO_PATH):
        if p.is_file():
            return p, False
    return None, False


def _num_list(v: Any, n: int) -> tuple[float, ...] | None:
    if (isinstance(v, (list, tuple)) and len(v) == n
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)):
        return tuple(float(x) for x in v)
    return None


def _camera(t: Mapping[str, Any], sources: dict[str, str]) -> CameraConfig:
    t = t if isinstance(t, Mapping) else {}
    flat: dict[str, Any] = {}
    aliases = {
        "x_mm": ("x_mm", "x"), "y_mm": ("y_mm", "y"), "z_mm": ("z_mm", "z"),
        "roll_deg": ("roll_deg", "roll"), "pitch_deg": ("pitch_deg", "pitch"), "yaw_deg": ("yaw_deg", "yaw"),
        "rotate": ("rotate_deg", "rotate", "image_rotate"), "flip_h": ("flip_h", "image_flip_h"),
        "flip_v": ("flip_v", "image_flip_v"), "fov_h_deg": ("hfov_deg", "fov_h_deg"),
        "fov_v_deg": ("vfov_deg", "fov_v_deg"), "fx": ("fx_px", "fx"), "fy": ("fy_px", "fy"),
        "cx": ("cx_px", "cx"), "cy": ("cy_px", "cy"), "width": ("out_w", "width"), "height": ("out_h", "height"),
        "bearing_offset_deg": ("bearing_offset_deg",),
    }
    for name, names in aliases.items():
        for n in names:
            if n in t:
                flat[name] = t[n]
                break
    vectors = {"position_mm": (("x_mm", "y_mm", "z_mm"), 3), "mount_rpy_deg": (("roll_deg", "pitch_deg", "yaw_deg"), 3),
               "fov_deg": (("fov_h_deg", "fov_v_deg"), 2), "output_size": (("width", "height"), 2)}
    for key, (names, n) in vectors.items():
        if key in t:
            vals = _num_list(t[key], n)
            if vals is None:
                log.warning("robot.toml camera.%s = %r ignored (want %d numbers)", key, t[key], n)
                continue
            for name, v in zip(names, vals):
                flat.setdefault(name, int(v) if key == "output_size" else v)
    cam = dataclass_from(CameraConfig, flat, "camera.", sources)
    if cam.rotate % 90 or cam.rotate % 360 not in (0, 90, 180, 270):
        log.warning("robot.toml camera.rotate = %r ignored (want 0/90/180/270)", cam.rotate)
        cam = dataclasses.replace(cam, rotate=0)
        sources["camera.rotate"] = "default"
    return dataclasses.replace(cam, rotate=cam.rotate % 360)


def _roi(v: Any, key: str) -> Roi | None:
    vals = _num_list(v, 4)
    if vals is None or not (0 <= vals[0] < 1 and 0 <= vals[1] < 1 and 0 < vals[2] <= 1 and 0 < vals[3] <= 1):
        log.warning("robot.toml %s = %r ignored (want [x,y,w,h] fractions 0..1)", key, v)
        return None
    return vals  # type: ignore[return-value]


def _hue_pairs(v: Any) -> Any:
    """[0,10,160,179] -> ((0,10),(160,179)); pairs pass through."""
    if (isinstance(v, (list, tuple)) and v and len(v) % 2 == 0
            and all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v)):
        return tuple((int(v[i]), int(v[i + 1])) for i in range(0, len(v), 2))
    return v


def _table(data: Mapping[str, Any], *path: str) -> Mapping[str, Any]:
    t: Any = data
    for k in path:
        t = t.get(k) if isinstance(t, Mapping) else None
    return t if isinstance(t, Mapping) else {}


def _px_roi(t: Mapping[str, Any], camera: CameraConfig) -> Roi | None:
    """roi_x/roi_y/roi_w/roi_h in px of the oriented output frame; w or h 0 = full frame."""
    vals = [t.get(k, 0) for k in ("roi_x", "roi_y", "roi_w", "roi_h")]
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in vals):
        log.warning("robot.toml light roi_x/y/w/h = %r ignored", vals)
        return None
    x, y, w, h = (float(v) for v in vals)
    if w <= 0 or h <= 0:
        return None
    from .geometry import oriented_size

    fw, fh = oriented_size(camera)
    return _roi([x / fw, y / fh, min(w / fw, 1.0), min(h / fh, 1.0)], "light.roi_*")


def config_from_dict(data: Mapping[str, Any], path: str | None = None) -> RobotConfig:
    """RobotConfig from an already parsed robot.toml (dict)."""
    sources: dict[str, str] = {}
    cam_t = _table(data, "camera")
    camera = _camera(cam_t, sources)

    light_t = dict(_table(data, "light") or _table(data, "camera", "light"))
    for k in ("red_hues", "green_hues", "green_core_hues"):
        if k in light_t:
            light_t[k] = _hue_pairs(light_t[k])
    light = dataclass_from(LightConfig, light_t, "light.", sources)
    if "roi" in light_t:
        roi = _roi(light_t["roi"], "light.roi")
    elif any(k in light_t for k in ("roi_x", "roi_y", "roi_w", "roi_h")):
        roi = _px_roi(light_t, camera)
    elif "light_roi" in cam_t:
        roi = _roi(cam_t["light_roi"], "camera.light_roi")
    else:
        roi = None
    sources["light.roi"] = "file" if roi is not None else "default"

    vis_t = dict(_table(data, "vision"))
    for src_key, dst, scale in (("detector_timeout_ms", "timeout_s", 1e-3), ("health_period_ms", "health_period_s", 1e-3),
                                ("detector_model", "model", None),
                                ("fresh_ms", "fresh_s", 1e-3), ("detector_min_conf", "min_conf", None)):
        if src_key in vis_t and dst not in vis_t:
            v = vis_t[src_key]
            vis_t[dst] = v * scale if scale and isinstance(v, (int, float)) and not isinstance(v, bool) else v
    bot_raw = _table(data, "bottle")
    if "vision_fresh_ms" in bot_raw and "fresh_s" not in vis_t and "fresh_ms" not in vis_t:
        v = bot_raw["vision_fresh_ms"]
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            vis_t["fresh_s"] = v / 1000.0
    vision = dataclass_from(VisionConfig, vis_t, "vision.", sources)
    url = urllib.parse.urlsplit(vision.detector_url)
    if url.hostname == "detector-pc":
        fixed = url._replace(netloc=url.netloc.replace("detector-pc", DETECTOR_PC_IP, 1)).geturl()
        log.warning("robot.toml vision.detector_url %s: 'detector-pc' is a Mac-only alias, using %s",
                    vision.detector_url, fixed)
        vision = dataclasses.replace(vision, detector_url=fixed)

    bot_t = {**_table(data, "camera", "bottle"), **bot_raw}
    if "radius_mm" in bot_t and "diameter_mm" not in bot_t:
        v = bot_t["radius_mm"]
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            bot_t["diameter_mm"] = 2.0 * v
    hues = _num_list(bot_t.get("hues"), 2)
    d_lo, d_hi = BottleConfig.hsv_lower, BottleConfig.hsv_upper
    if hues is not None or any(k in bot_t for k in ("s_min", "v_min", "s_max", "v_max")):
        lo_h, hi_h = (hues if hues is not None else (d_lo[0], d_hi[0]))
        num = lambda k, d: int(bot_t[k]) if isinstance(bot_t.get(k), (int, float)) else d  # noqa: E731
        bot_t.setdefault("hsv_lower", [int(lo_h), num("s_min", d_lo[1]), num("v_min", d_lo[2])])
        bot_t.setdefault("hsv_upper", [int(hi_h), num("s_max", d_hi[1]), num("v_max", d_hi[2])])
    bottle = dataclass_from(BottleConfig, bot_t, "bottle.", sources)
    return RobotConfig(camera=camera, vision=vision, bottle=bottle, light=light, light_roi=roi,
                       path=path, sources=sources)


def load_config(path: str | os.PathLike | None = None) -> RobotConfig:
    """Read robot.toml (see the module doc for the search order). Never raises."""
    p, explicit = resolve_path(path)
    if p is None:
        log.warning("no robot.toml found (%s, %s, $%s); using built-in defaults", SYSTEM_PATH, REPO_PATH, ENV_VAR)
        return config_from_dict({})
    try:
        with open(p, "rb") as f:
            data = tomllib.load(f)
    except FileNotFoundError:
        log.warning("robot.toml %s not found%s; using built-in defaults", p, " (explicit path)" if explicit else "")
        return config_from_dict({})
    except (OSError, tomllib.TOMLDecodeError) as e:
        log.warning("robot.toml %s unreadable (%s); using built-in defaults", p, e)
        return config_from_dict({})
    cfg = config_from_dict(data, str(p))
    n_file = sum(1 for v in cfg.sources.values() if v == "file")
    log.info("config %s: %d vision keys from file, %d defaults", p, n_file, len(cfg.sources) - n_file)
    return cfg
