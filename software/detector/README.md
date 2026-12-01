# detector/: AI bottle detector server

This small web server finds the target bottle in one camera picture. It runs on the detector PC (a desktop PC with a GPU on the same network as the robot), not on the robot. The Raspberry Pi 3B+ on the robot is too slow for a neural network: by a published benchmark a Pi 3 runs the small YOLO11n model at well under one frame per second, while the detector PC answers in about 20 ms.

The server only returns a box around the bottle. The Pi turns that box into an angle and a distance with plain camera geometry, and the final grab is aimed with the front laser distance sensor (see "How the robot uses the answer" below).

Network addresses in this copy are documentation examples: the detector PC appears as `192.0.2.10` (set it to your detector PC's address) and its host alias as `detector-pc`.

Words used on this page:
- **Neural network / CNN**: a stack of learned filters that turn an image into object guesses. CNN = convolutional neural network.
- **Pre-trained**: trained by someone else on a large public photo set. We use the weights as downloaded.
- **YOLO**: "You Only Look Once", a family of fast object detectors that look at the whole image in one pass.
- **Bounding box**: the rectangle around a found object, given as pixel corners [x1, y1, x2, y2] (origin top-left, y down).
- **Confidence**: the network's score from 0 to 1 that a box really holds the object.
- **NMS** (non-max suppression): when several boxes cover one object, keep the best one and drop those that overlap it.
- **Open-vocabulary**: the class list is not fixed; you type the class as text (a "prompt").
- **COCO**: a public photo set with 80 everyday classes; class 39 is "bottle".
- **Fine-tuning**: training a pre-trained network further on your own labelled photos. We did not do this.
- **JSON**: a plain-text format for structured data (`{"found": true, ...}`).
- **HTTP endpoint**: a web address the server answers, like `/bottle`.

## The models

| Name in the server | Model | Size | What it detects | Weights file |
|---|---|---|---|---|
| `yoloe-26s` | Ultralytics YOLOE-26s, open-vocabulary | "s" = small checkpoint | Whatever the text prompt says. Our prompt is `"bottle"`, set once at start ([server.py#L40](server.py#L40), [#L75](server.py#L75)). | `yoloe-26s-seg.pt`. This is a segmentation checkpoint, but we use only its boxes, not its masks. |
| `coco` | Ultralytics YOLO11n, trained on COCO | "n" = nano, the smallest | Only COCO class 39, "bottle" ([server.py#L93](server.py#L93)). | `yolo11n.pt` |
| `auto` (default) | YOLOE-26s first; YOLO11n only if YOLOE finds nothing | | | ([server.py#L177](server.py#L177)) |

Model list: [server.py#L43](server.py#L43). Both are stock Ultralytics weights. **No training or fine-tuning was done.**

## Input: what the robot sends

- **Endpoint:** `POST /bottle` on port 8766.
- **Body:** the raw bytes of one JPEG image (`Content-Type: image/jpeg`). Any size works.
- **What the Pi sends:** one camera frame, 320x180 pixels, JPEG quality 80, at most 5 per second ([../pi/python/src/g5vision/detector_client.py](../pi/python/src/g5vision/detector_client.py), [../pi/python/src/g5vision/config.py](../pi/python/src/g5vision/config.py)). The Pi sends only while the run is looking for the bottle (the last inbound leg and the approach), and only one request at a time: if the last one has not come back, the new frame is skipped, so the camera loop never waits.
- **Optional query settings** (defaults in [server.py#L200-L202](server.py#L200)):

| Setting | Default | Meaning |
|---|---|---|
| `model` | `auto` | `auto`, `yoloe-26s` or `coco` |
| `thr` | 0.25 | Minimum confidence |
| `min_h` | 0.05 | Minimum box height as a fraction of the image height (9 px at 180 px) |
| `imgsz` | 640 | Size the network scales the image to (library default) |
| `prompt` | (none) | Changes the YOLOE prompt. Avoid it: it changes the prompt for every client and costs about 0.3 s. |

`GET /health` returns `{"ok": true, "models": [...], "default": "auto", "prompt": "bottle", "gpu": ..., "uptime_s": ..., "requests": ...}`. The Pi uses it to check that the server is up.

## Output: the JSON reply

| Field | Meaning |
|---|---|
| `ok` | `true` if the request worked. On any error: `{"ok": false, "error": "<one line>"}`, still with HTTP status 200. |
| `found` | `true` if a box passed the pick rule |
| `box` | `[x1, y1, x2, y2]` in pixels, or `null` |
| `cx`, `cy` | Box centre as a fraction (0 to 1) of the image width and height |
| `w`, `h` | Box width and height as fractions of the image |
| `conf` | Confidence of the chosen box (0 to 1) |
| `model` | Which network answered (`yoloe-26s` or `coco`) |
| `n` | How many boxes were over the threshold |
| `width`, `height` | Image size in pixels |
| `ms`, `infer_ms` | Server time (with JPEG decode) and network time, in milliseconds |

Built in [server.py#L120](server.py#L120). The server sends **no angle or distance**: the Pi works those out.

## How it is adapted to our maze

We did not retrain anything. We adapted the pre-trained models with settings and rules:

1. **Prompt.** We tested prompts on photos. `"bottle"` found 19 of 24 bottle photos; `"plastic water bottle"` found only 5 of 29 (older photo set). So the prompt is `"bottle"`.
2. **Confidence cut 0.25.** The Ultralytics default. On our photo test it kept 19 of 24 bottles with 1 false hit in 11 photos without bottles. A cut of 0.05 found 21 but gave 3 false hits.
3. **Class filter.** The COCO fallback keeps only class 39, "bottle".
4. **Pick rule** ([server.py#L107](server.py#L107)): keep the single box with the highest confidence over 0.25 whose height is at least 5 % of the image. This drops tiny far-away hits.
5. **At most 10 boxes per image** from the network ([server.py#L81](server.py#L81)). Duplicate boxes are merged by the library's built-in NMS with its default settings.
6. **Fallback model.** If YOLOE finds nothing, YOLO11n gets a try (`auto` mode).
7. **Warm-up.** Both models load once at start, run a few dummy images, and stay on the GPU, so the first real frame is fast ([server.py#L161](server.py#L161)).

Photo test results (24 photos with bottles, 11 without, resized to 320 px wide):

| Model (prompt) | Found at 0.25 | False hits |
|---|---|---|
| `yoloe-26s` ("bottle") | 19/24 | 1/11 |
| `coco` | 17/24 | 1/11 |
| `auto` | 19/24 | 1/11 |

Limit: both models missed clear plastic bottles lying on their side. The photos were public internet photos, not frames from our robot's camera.

## How fast

| Measurement | Median | 90th percentile |
|---|---|---|
| Server time on real 320x180 robot frames (11,511 frames, from the server log) | 19.2 ms | 22.4 ms |
| Server time on a 320x240 test image, measured on the detector PC itself | 11.0 ms | 16.8 ms |
| Full round trip from the laptop to the detector PC and back over the network | 61 ms | 76 ms |

The round trip from the Pi was not logged. Requests arrived about every 200 ms (one per frame), which suggests they nearly always finished within a frame.

## If the detector PC is offline

The Pi client ([../pi/python/src/g5vision/detector_client.py](../pi/python/src/g5vision/detector_client.py)) handles this on its own:

1. Each request times out after 400 ms (`detector_timeout_ms` in [../config/robot.toml](../config/robot.toml) `[vision]`).
2. After 3 failures in a row, or at once on a refused connection, the server is marked unhealthy ([detector_client.py#L43](../pi/python/src/g5vision/detector_client.py#L43)). The Pi stops sending frames and checks `/health` every 2 s until it answers again.
3. An answer older than 0.5 s is ignored.
4. While the AI answer is stale or the server is unhealthy, the Pi uses a simple colour finder instead ([../pi/python/src/g5vision/bottle.py](../pi/python/src/g5vision/bottle.py)): it looks for a tall blob in an HSV colour range (hue 90-130, saturation and brightness at least 60) and gives it a confidence of at most 0.6. These colour values are estimates and were never tuned on the real bottle.
5. The run does not need the AI to finish. Before every approach the robot sweeps its front laser distance sensor (ToF) left and right to find the stand, and that sweep sets the final aim. In all five recorded automatic and assisted runs that reached the grab, the camera had lost the bottle by the time the robot stopped, so the aim came from the ToF sweep.

## How the robot uses the answer

```mermaid
sequenceDiagram
    participant V as g5vision (Pi)
    participant D as detector PC
    participant R as robotd and g5-run (Pi)
    V->>D: POST /bottle (320x180 JPEG)
    D-->>V: JSON: found, box, cx, cy, w, h, conf, model
    V->>V: box to bearing and distance (pinhole model)
    V->>R: bottle line: found, bearing, distance, source
    R->>R: median bearing of the last 1 s, used if within 30 degrees
    R->>R: front ToF sweep, approach, grab
```

The bearing comes from the box centre with the pinhole camera model: angle = atan((160 - u) / 369.6), where u is the box centre in pixels and 369.6 px is the focal length ([../pi/python/src/g5vision/geometry.py](../pi/python/src/g5vision/geometry.py)). Note: `detector_prompt` in [../config/robot.toml](../config/robot.toml) is not read by the Pi; the prompt is the server's own default.

## How to run it

You need a PC with an NVIDIA GPU (CPU works for testing, but slowly) and Python 3.12.

1. Install PyTorch with CUDA first. Our GPU (NVIDIA RTX PRO 5000, Blackwell) needs the CUDA 12.8 build:
   `pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128`
2. Install the rest: `pip install -r requirements.txt` ([requirements.txt](requirements.txt)). One line installs from a git address, so git must be installed.
3. Start the server from this folder: `python server.py --console`
   The model weights are looked for in `weights/` next to `server.py`. If they are missing, Ultralytics normally downloads them on first start (needs internet once).
4. Check it: open `http://<detector address>:8766/health` in a browser, or send a picture:
   `curl -s --data-binary @frame.jpg -H "Content-Type: image/jpeg" http://<detector address>:8766/bottle`
5. Point the robot at it: `detector_url` in [../config/robot.toml](../config/robot.toml) `[vision]`.

Flags ([server.py#L253](server.py#L253)):

| Flag | Default | Meaning |
|---|---|---|
| `--host` | `0.0.0.0` | Address to listen on (all) |
| `--port` | 8766 | Port |
| `--models` | `yoloe-26s,coco` | Which models to load (env `G5_DET_MODELS`) |
| `--default` | `auto` | Model used when a request names none (env `G5_DET_DEFAULT`) |
| `--prompt` | `bottle` | YOLOE text prompt |
| `--device` | `cuda:0` | GPU to use, or `cpu` |
| `--log` | `logs/server.log` | Log file |
| `--console` | off | Log to the console instead of the file |

Environment variables `G5_DET_ROOT` and `G5_DET_WEIGHTS` move the working folder and the weights folder.

## Tests

`pytest tests` from this folder ([tests/test_server.py](tests/test_server.py)). Most tests use fake models and run on any computer: health, default `auto`, box scaling, the threshold and `min_h` rules, the COCO fallback and error replies. Two tests load the real models and are skipped without a CUDA GPU.
