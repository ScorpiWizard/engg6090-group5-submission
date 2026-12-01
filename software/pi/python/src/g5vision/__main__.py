"""g5-vision service: camera -> detectors -> robotd.

    g5-vision --source synthetic:red --no-robotd --once

Camera on demand (Pi power budget): the camera is open only while vision is ON
and the mode is not idle. robotd says ON/OFF with {"t":"vision","on":bool}
(sent after hello_ack and on every change; default OFF). With --no-robotd,
--on/--off decides (default on). While off the process only keeps the socket
and the 2 Hz heartbeat: ~0 CPU, camera released.

Config: robot.toml is read once at start (--config, else $G5_ROBOT_TOML,
/opt/g5/config/robot.toml, the repo's config/robot.toml, or defaults; see
config.py). Every frame is oriented (rotate/flip from [camera]) right after it
is read, so the light, the bottle and any frame callback see the upright image.

Loop when on: read a frame, follow robotd's "mode" (find_light: light every
frame, inside [light] roi; state/conf debounced n of m ([camera.light]
debounce_n/debounce_m), raw_state/raw_conf/raw_bbox = this frame alone; find_bottle: bottle every frame: the AI detector on
detector-pc when healthy and its answer is < fresh_s old, else the HSV fallback; the
line carries bearing_deg / source / dist_mm when found), capped at --fps. Logs go to stderr (journald). SIGTERM/SIGINT stop it
cleanly. Exits 1 if the open camera gives no frame for --no-frame-exit seconds, so
systemd (Restart=on-failure) can restart it.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import sys
import threading
import time
from typing import Callable, Sequence

from .client import MODES, RobotdClient, StdoutSink, default_sock_path

log = logging.getLogger("g5vision")
HB_PERIOD = 0.5  # s, 2 Hz
ONCE_AI_WAIT_S = 1.5  # --once: how long to wait for the detector server at most

# Every oriented frame goes to the MJPEG server (stream.py, only encodes while a viewer
# waits), the frame recorder (recorder.py, robotd {"t":"recording",...}) and any
# run_loop(frame_callbacks=[fn(frame, ts)]). The camera is open while
# (vision on and mode != idle) or a viewer waits or a recording is active or
# want_camera() says so; detectors run only in the first case.
FrameCallback = Callable[["object", float], None]


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="g5-vision", description=__doc__.splitlines()[0])
    p.add_argument("--source", default=os.environ.get("G5_CAMERA", "auto"),
                   help="pi | cv:N | cv:/video | file:/img-or-dir | synthetic:red|green|none | auto "
                        "(default: $G5_CAMERA or auto)")
    p.add_argument("--sock", default=default_sock_path(),
                   help="robotd socket (default: $G5_API_SOCK or /run/robotd/api.sock)")
    p.add_argument("--fps", type=float, default=float(os.environ.get("G5_FPS", 5.0)),
                   help="frame rate (camera and loop; default $G5_FPS or 5)")
    onoff = p.add_mutually_exclusive_group()
    onoff.add_argument("--on", dest="start_on", action="store_true", default=None,
                       help="start with the camera on (default: on with --no-robotd, else off until robotd says on)")
    onoff.add_argument("--off", dest="start_on", action="store_false")
    p.add_argument("--once", action="store_true", help="process one frame, print JSON, exit")
    p.add_argument("--no-robotd", action="store_true", help="print messages to stdout instead of sending")
    p.add_argument("--mode", choices=sorted(MODES), default="find_light",
                   help="mode until robotd says otherwise (default find_light)")
    p.add_argument("--lens", type=float, default=2.0, help="pi: lens position in dioptres (default 2.0 = 0.5 m)")
    p.add_argument("--exposure-us", type=int, default=None, help="pi: fixed exposure time (default auto)")
    p.add_argument("--gain", type=float, default=None, help="pi: analogue gain with --exposure-us")
    p.add_argument("--save-frame", metavar="PNG", help="with --once: also save the (oriented) frame")
    p.add_argument("--config", default=None,
                   help="robot.toml (default: $G5_ROBOT_TOML, /opt/g5/config/robot.toml, repo config/robot.toml)")
    p.add_argument("--no-ai", action="store_true", help="bottle: HSV fallback only, never call the detector server")
    p.add_argument("--stand-mm", type=float, default=None,
                   help="bottle stands on something this high (mm above the floor); overrides robot.toml [bottle] stand_height_mm")
    p.add_argument("--no-stream", action="store_true", help="no MJPEG server (http://127.0.0.1:PORT/stream.mjpg)")
    p.add_argument("--stream-port", type=int, default=int(os.environ.get("G5_STREAM_PORT", 8091)),
                   help="MJPEG server port (default $G5_STREAM_PORT or 8091; 0 = any free port)")
    p.add_argument("--max-frames", type=int, default=0, help="stop after N loop iterations (tests)")
    p.add_argument("--no-frame-exit", type=float, default=5.0, help="exit 1 after this many s without frames")
    p.add_argument("--log-level", default=os.environ.get("G5_LOG_LEVEL", "INFO"))
    return p


def _open_source(args):
    from .camera import make_source

    pi_kwargs = {"lens_position": args.lens, "exposure_us": args.exposure_us, "gain": args.gain,
                 "fps": args.fps}
    return make_source(args.source, **pi_kwargs)


def _light(frame, cfg):
    from .geometry import crop_roi
    from .traffic_light import detect_light

    view, (x0, y0) = crop_roi(frame, cfg.light_roi)
    r = detect_light(view, cfg.light)
    if r.bbox is not None and (x0 or y0):
        x, y, w, h = r.bbox
        r = type(r)(r.state, r.conf, (x + x0, y + y0, w, h))
    return r


def _bottle_finder(args, cfg):
    from .detector_client import BottleFinder

    vision = None if args.no_ai else cfg.vision
    return BottleFinder(cfg.camera, cfg.bottle, vision)


def _bottle_dict(b) -> dict:
    d = {"found": b.found, "cx": b.cx, "cy": b.cy, "w": b.w, "h": b.h, "conf": b.conf, "source": b.source}
    if b.found:
        d.update(bearing_deg=b.bearing_deg, dist_mm=b.dist_mm, axle_bearing_deg=b.axle_bearing_deg,
                 axle_dist_mm=b.axle_dist_mm, dist_src=b.dist_src, clipped=b.clipped)
    return d


def _send_bottle(sink, b) -> None:
    if b.found:
        sink.send_bottle(True, b.cx, b.cy, b.w, b.h, b.conf,
                         bearing_deg=b.bearing_deg, source=b.source, dist_mm=b.dist_mm,
                         axle_bearing_deg=b.axle_bearing_deg, axle_dist_mm=b.axle_dist_mm,
                         dist_src=b.dist_src, clipped=b.clipped)
    else:
        sink.send_bottle(False, b.cx, b.cy, b.w, b.h, b.conf)


def run_once(args, cfg) -> int:
    import cv2

    from .geometry import orient

    with _open_source(args) as src:
        frame = src.read()
    if frame is None:
        print(json.dumps({"t": "error", "msg": f"no frame from {args.source}"}))
        return 1
    frame = orient(frame, cfg.camera)
    if args.save_frame:
        cv2.imwrite(args.save_frame, frame)
    light = _light(frame, cfg)
    finder = _bottle_finder(args, cfg)
    try:
        c = finder.client
        if c is not None:  # one frame: wait (bounded) for the server instead of the loop's fire-and-forget
            end = time.monotonic() + ONCE_AI_WAIT_S
            c.submit(frame)  # starts the health check
            while not c.healthy and c.fails == 0 and time.monotonic() < end:
                time.sleep(0.02)
            if c.healthy and c.submit(frame):
                while c.busy and time.monotonic() < end:
                    time.sleep(0.02)
        bottle = finder.find(frame, submit=False)
        detector = None if c is None else {"url": c.url, "healthy": c.healthy, "error": c.last_error}
    finally:
        finder.close()
    print(json.dumps({
        "t": "once", "source": args.source, "shape": list(frame.shape), "config": cfg.path,
        "light": {"state": light.state, "conf": light.conf, "bbox": light.bbox},
        "bottle": _bottle_dict(bottle), "detector": detector,
    }))
    return 0


def _start_stream(args):
    from .stream import MjpegServer

    try:
        return MjpegServer(host="127.0.0.1", port=args.stream_port).start()
    except OSError as e:  # port taken: run without the live view
        log.warning("mjpeg server not started on port %s: %s", args.stream_port, e)
        return None


def run_loop(args, stop: threading.Event, cfg=None, frame_callbacks: Sequence[FrameCallback] = (),
             want_camera: Callable[[], bool] | None = None, stream=None, recorder=None) -> int:
    """stream / recorder: pass instances to inject them (tests); default: MjpegServer on
    --stream-port (none with --no-stream) and a Recorder(). Both are closed on exit."""
    from .config import RobotConfig
    from .geometry import orient
    from .recorder import Recorder
    from .traffic_light import Debouncer

    cfg = cfg if cfg is not None else RobotConfig()
    if stream is None and not args.no_stream:
        stream = _start_stream(args)
    rec = recorder if recorder is not None else Recorder()
    sink = StdoutSink() if args.no_robotd else RobotdClient(args.sock)
    sink.start()
    if isinstance(sink, RobotdClient):
        sink.wait_connected(0.5)  # don't block startup if robotd is down
    mode = args.mode
    vision_on = args.start_on if args.start_on is not None else bool(args.no_robotd)
    try:
        debounce = Debouncer(cfg.light.debounce_n, cfg.light.debounce_m)
    except (TypeError, ValueError):
        log.warning("[camera.light] debounce_n/debounce_m = %r/%r invalid, using 3/5",
                    cfg.light.debounce_n, cfg.light.debounce_m)
        debounce = Debouncer()
    finder = None  # created the first time find_bottle needs it (starts the detector client)
    period = 1.0 / args.fps if args.fps > 0 else 0.0
    next_hb = 0.0
    last_frame = time.monotonic()
    frames = 0
    loops = 0
    src = None
    log.info("vision start: source=%s sock=%s fps=%s mode=%s camera=%s config=%s",
             args.source, "stdout" if args.no_robotd else args.sock, args.fps, mode,
             "on" if vision_on else "off (waiting for robotd)", cfg.path or "defaults")
    try:
        while not stop.is_set():
            t0 = time.monotonic()
            for msg in sink.poll():
                if msg["t"] == "mode" and msg.get("mode") in MODES and msg["mode"] != mode:
                    log.info("mode %s -> %s", mode, msg["mode"])
                    mode = msg["mode"]
                    debounce.reset()
                elif msg["t"] == "vision" and isinstance(msg.get("on"), bool) and msg["on"] != vision_on:
                    log.info("vision %s", "on" if msg["on"] else "off")
                    vision_on = msg["on"]
                elif msg["t"] == "recording":
                    rec.handle(msg)
            detecting = vision_on and mode != "idle"
            want = (detecting or (stream is not None and stream.wants_frames()) or rec.active
                    or bool(want_camera is not None and want_camera()))
            if want and src is None:
                src = _open_source(args)
                last_frame = time.monotonic()
                debounce.reset()
            elif not want and src is not None:
                src.close()
                src = None
                log.info("camera closed")
            if src is not None:
                frame = src.read()
                if frame is None:
                    if t0 - last_frame > args.no_frame_exit:
                        log.error("no frame for %.1f s, exiting", t0 - last_frame)
                        return 1
                else:
                    last_frame = t0
                    frame = orient(frame, cfg.camera)
                    if stream is not None:
                        stream.publish(frame)
                    rec.offer(frame, t0)
                    for cb in frame_callbacks:
                        try:
                            cb(frame, t0)
                        except Exception:
                            log.exception("frame callback failed")
                    if detecting and mode == "find_light":
                        r = _light(frame, cfg)
                        state, conf = debounce.update(r.state, r.conf)
                        sink.send_light(state, conf, r.state, r.conf, r.bbox)
                    elif detecting and mode == "find_bottle":
                        if finder is None:
                            finder = _bottle_finder(args, cfg)
                        _send_bottle(sink, finder.find(frame))
                frames += 1
            loops += 1
            now = time.monotonic()
            if now >= next_hb:
                sink.send_hb()
                next_hb = now + HB_PERIOD
            if args.max_frames and loops >= args.max_frames:
                break
            # Camera on: pace to --fps. Off: just watch the socket a few times a second.
            wait = period if src is not None else 0.2
            stop.wait(max(0.0, wait - (time.monotonic() - t0)))
    finally:
        if src is not None:
            src.close()
        if finder is not None:
            finder.close()
        if stream is not None:
            stream.close()
        rec.close()
        sink.close()
    log.info("vision stop after %d frames", frames)
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    logging.basicConfig(stream=sys.stderr, level=args.log_level.upper(),
                        format="%(levelname)s %(name)s: %(message)s")
    from .config import load_config

    cfg = load_config(args.config)
    if args.stand_mm is not None:
        import dataclasses

        cfg = dataclasses.replace(cfg, bottle=dataclasses.replace(cfg.bottle, stand_height_mm=float(args.stand_mm)))
    if args.once:
        return run_once(args, cfg)
    stop = threading.Event()
    if threading.current_thread() is threading.main_thread():
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, lambda *_: stop.set())
    return run_loop(args, stop, cfg)


if __name__ == "__main__":
    sys.exit(main())
