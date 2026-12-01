# pi/panel — G5 web control panel

Stdlib-only Python 3 server (`g5panel.py`) that runs on the Pi next to robotd and serves the control page on
port 8090; the page is plain HTML/CSS/JS in `web/` (no CDN, no build step), so it works with the Pi offline.
Tabs: **Run**, **Drive**, **Camera**, **Pi + link**, **Runs**, **Calibration**, **Test**, **Arm**; big STOP always in the header.
Header (main status pills, "more" for the rest, Take control, STOP) and the tab bar stay at the top; every tab fits one laptop
screen (checked at 1280x710 .. 1440x900), long lists (calibration keys, runs, legs, saved arm positions) scroll inside their box.
The log is a drawer (Log button, closed by default; a red count shows new errors) and its newest line runs in the tab bar.

Owner: team. Talks to robotd's local API (the team interface spec, "pi-software" and "v1").

## Open it
- From the Mac: **`g5`** (Terminal). It checks g5-robot answers over Tailscale and opens http://g5-robot:8090,
  or says in plain words why not (Pi off / Tailscale off / panel down). `g5 --sim` runs the local stack
  (`just sim-stack` once the team adds it; until then robotd with no ESP32 + the panel) and opens
  http://127.0.0.1:8090. `g5 status`, `g5 ssh`, `g5 logs [-u g5-panel]`. Install once: `just mac-install`
  (symlink `~/.local/bin/g5`; undo `just mac-uninstall`).
- On the Pi it runs as `g5-panel.service` (`just pi-deploy`; deploy must copy `pi/panel/web/` too).
- First control you use takes the "driver" seat. Other browsers are view-only (they can still press STOP,
  stop a run and abort a leg).
- By hand (Mac or Pi): `python3 pi/panel/g5panel.py --sock /run/robotd/api.sock --port 8090`.

## Files
| Path | What |
|---|---|
| `g5panel.py` | HTTP server: page files, SSE, `/api` allow-list + range checks, motor/drive expiry, driver seat, camera proxy, power, runs, baseline. |
| `web/index.html`, `style.css`, `core.js` | Header, tabs, log, STOP, SSE, `window.G5` (api, get, on, onStop, onTab, state). |
| `web/run.js` | Run tab. |
| `web/drive.js` | Drive tab: camera + lights + pad + Rest / Pick up / Let go; Advanced box (keyboard + gamepad details, legs, record). |
| `web/status.js` | Pi + link tab and Camera tab. |
| `web/runs.js`, `web/calib.js` | Runs tab (list, download, replay plot) and Calibration tab. |
| `web/test.js` | Test tab (encoders, sensors, I2C scan, servos, probe firmware: the old one-page panel). |
| `web/arm.js`, `web/arm.css`, `web/armsim.js`, `web/armteach.js` | Arm tab: Teach mode (pose the real arm, save positions) + Plan (sim) mode (3D view, plan, live). Pure maths: armsim.js (FK, capsule clearance, ramps, live state), armteach.js (teach rules: speed-rule ramp times, wake/limp/go-to/save checks, keys); both node-tested. |
| `web/test_arm_model.json`, `web/test_arm_parity.json` | Arm test fixtures: a copy of the REAL `config/arm_model.json` and armgeo.py's `fk()` of every pose (never served). Regenerate with `python3 pi/panel/gen_arm_fixtures.py` after the model changes (`test_arm_parity.cjs` fails until you do). |
| `test_g5panel.py`, `web/test_*.cjs`, `web/test_*.mjs` | Python tests (fake robotd, real robotd) and node tests of the page logic. |

## Tabs
| Tab | What it does |
|---|---|
| **Run** | Start a run (mode auto / assisted / manual, route, label; auto asks to confirm), Pause, Resume, Stop run. Live `run_state`: state banner, leg, elapsed, red-light wait, run id, traffic light + bottle from vision. Legs-done table (`leg_done`). |
| **Drive** | **One screen to run the robot** (2026-11-26): live camera (MJPEG only while the tab is shown, the page visible and the camera button on; choice kept in localStorage `g5drvcam`), status lights over it (robot = page + robotd + ESP32 link, Wi-Fi = ping watch, arm = rest / holding / limp / moving / unknown from `arm_state`, front ToF distance), a big hold-to-move pad with a closed-by-default **Drive speed** drawer (Slow 120 / Normal 200 / Fast 400 mm/s, turn 60 / 90 / 150 deg/s; sets the Advanced Speed + Turn sliders, kept in localStorage `g5drvspeed`), and exactly four arm buttons: **Rest pose** (`teach_pose` to arm_model.json "ready", the team's balanced pose, 30 deg/s; a limp arm is woken joint by joint after a confirm; refused if "ready" points straight up), **Pick up bottle** (`grab`; refused while holding) and **Let go bottle** (panel `{"t":"release"}`, onto the stand: [arm] release_sequence) and **Drop on floor** (panel `{"t":"release","where":"floor"}`: [arm] floor_release_sequence), both only while the arm holds the carry pose, one at a time. Step dots + a success flash. Footer: Practice grab (`grab` dry) and Turn off Pi (`G5.turnOffPi`, status.js). Everything else is unchanged inside the collapsed **Advanced** box: Keyboard (arrows/WASD, hold; keys combine: W+A / W+D = forward arc steered like a car at a fixed radius (turn rate grows with speed, up to half the Turn rate), A or D alone = spin at the full rate, S+A / S+D = reverse arc steered like a car (S+A backs toward the left rear), W+S and A+D cancel; hold Shift = 40 % speed and turn; only the newest key is timed for a lost keyup, since the OS auto-repeats only that one: 2 s before its first repeat, 0.6 s after; timer off for the session if this Mac's repeat turns out off or slower) and **gamepad** (left stick = speed, right stick = turn, expo; **hold RB = deadman**; B/Start = STOP). Sends `{"t":"drive","v_mm_s","w_dps"}` at 10 Hz with a ramp: throttle 600 mm/s², steering 360 deg/s², letting go (keys or RB) brakes smoothly at 1500 mm/s² / 1200 deg/s² (harder at high speed: 200 mm/s stops in ~0.15 s, 1000 mm/s in ~0.5 s), reversing brakes through 0; STOP, blur, hidden tab, Cmd, a frozen pad and a bad link still zero at once; falls back to raw `motors` when robotd has no drive (API < 2 or "unsupported"). Speed/turn sliders. Ping RTT pill: slow link halves speed, bad link stops. Interlock switches (red light, too close; link loss always on). **Pick up bottle** (`grab`) with clear refusal text. **Record** toggle for free driving. Assisted helpers: follow wall to next turn, turn left/right 90, turn 180, abort leg. Keys work only while this tab is open. |
| **Camera** | Live MJPEG only while the tab is open (the camera is released when you leave or hide the tab), Snapshot + save. Proxies g5-vision `http://127.0.0.1:8091/stream.mjpg` / `snapshot.jpg`; if g5-vision is not running it says `just pi-vision on`. |
| **Pi + link** | Pi power every 3 s (`vcgencmd get_throttled` decoded: under-voltage now / ever, throttled, temp, ARM clock, core V, hwmon live alarm). Link: robotd + API version, ESP32 link, protocol match, firmware, features (MOTION = legs/drive), params pushed, ESP32 on default params, IMU, too-close veto, frame counters. **Turn off Pi** button (see Safety). |
| **Runs** | Recorded runs (`{"t":"runs"}`), newest first; Download (`/runs/<id>.tar.gz`); View: meta + replay plots (trajectory from encoders + yaw, ToF over time, leg markers, time scrubber). |
| **Calibration** | robot.toml values (`{"t":"params"}`) by section, filter; edit one live (`{"t":"param"}`), Save to robot.toml (`params_save`, keeps a backup), Reload from file; values that differ from git are marked. |
| **Arm** | Two modes (switch at the top). **Teach** (default; moves the REAL arm, see "Arm teach" below): one screen with the camera, the live arm sim (side view, solid = last command, ghost = sliders / wake-at values), six joint rows (base, shoulder, elbow, wrist pitch, wrist roll, gripper: ON / LIMP / UNKNOWN badge, commanded pulse + angle, slider over the model's min_us..max_us with the limits printed, -50 -10 +10 +50, Wake at N / Limp), Wake all (one at a time), Save (name + quick names + note) and the saved positions list (Go to, Delete), LIMP ALL (STOP). Keys (Teach mode, not while typing): Up/Down or 1-6 select a joint, Left/Right = -10/+10 us, Shift = 50; no key wakes a joint. **Plan (sim)** (sends nothing): 3D simulation of the arm from `config/arm_model.json`. **Sends nothing to the robot.** Canvas view (drag = turn, wheel = zoom, shift-drag = move; Side / Top / Front / 3D): floor grid, robot body boxes, bottle, arm links as capsules, jaws open/closed from the gripper pulse. A link closer than `clearance_mm` to a body box or the floor turns red, with the pair and mm in a red bar. **Plan** (sim only): "all poses" (trial order) or "grab sequence" (robot.toml `[arm] grab_sequence` then `release_sequence`, names resolved in arm_model.json; any name missing = all poses, with a note; the wake steps robotd sends first are not shown), with each "say" text and a ramp check per step (armgeo rules incl. joint speed at the eased ramp's peak, 1.5 x average, > `max_deg_per_s`) (worst clearance over the whole ramp from the step before, plus armgeo.py's `check` if present); Play / Step / Back / To start animate the ramp over `duration_ms` (straight pulse line eased in and out, smoothstep, like the firmware; speed x0.5-x4); one slider per joint (sim only) with pulse, angle, claw tip and grip point xyz; "Show pose JSON". The tab re-reads the model every 2 s while open (ETag, 304 when unchanged) and after each armtrial step, so a page left open never draws an old model; the line under Plan shows when it was read and the zeros/forearm it uses. **Live**: where the real arm was told to be, drawn solid (plan arm = faint ghost); see "Arm tab live feed" below. |
| **Test** | Encoders, ToF, colour (raw counts + robotd's classified `colour_light` state), battery, request sensors, I2C scan, telemetry Hz, zero heading, gyro calibrate, servos ch 0-5 + free channel, probe firmware commands. |

Features are decoded from the ESP32 Hello: full build = LINK DRIVE ENCODERS I2C TOF COLOUR ARM STATUS_LED (+ IMU, MOTION in v1);
probe build 0x281 = LINK STATUS_LED PROBE (no DRIVE: motors refused; use Test > motor_pulse, wheels off the ground).

## Safety
- Nothing moves on page load or reconnect. Motors/drive only move from a control you hold; servos from a slider you release (Test tab) or an Arm-tab Teach control (ramped at <= 30 deg/s; a limp joint only on its Wake button).
- Drive tab helpers also have **Back 150** (reverse leg, 150 mm at 100 mm/s; leg_done dist_mm is negative) and **Scan aim**
  (sweep +-12 deg on the front ToF, aim at the closest object within 800 mm; SensorLost = nothing found; Refused while
  tof.range_trusted = 0: "remove ToF film + set tof.range_trusted = 1"). Both refused during another browser's run.
- Run tab: the big timer is `scored_s` (wall time minus red-light wait = what the lab scores); driving time
  (`elapsed_s`) is small beside it. A paused run shows its reason in a red bar with a Resume button.
- During an auto/assisted run only the browser that started it may drive/motors/leg/grab (409 "a run is active
  (started by browser X)", shown as a banner on the Drive tab; robotd refuses other clients the same way). STOP always
  works. If the owner's page is gone, the next browser to drive becomes the owner (so someone can Resume).
- **STOP** (header button, Esc, Space unless typing in a text field; any browser): `POST /api/stop` = `{"t":"stop"}` (motors off, leg aborted, servos limp: the arm
  drops what it holds) and then `{"t":"run","cmd":"stop"}` so a route cannot send its next leg. It goes over its own robotd
  connection (never waits behind a slow command) and is served even when the panel is at its connection limit. Not
  confirmed within 1 s -> red "STOP NOT CONFIRMED" banner.
- **Turn off Pi** (Pi + link tab; driver seat): confirm "Turn off the Pi? The arm goes limp." -> `/api {"t":"shutdown"}`. Refused (409, `run_active`) while any run is going; the page asks again and sends `"force": true`. Server: stop + run stop (servos limp, the arm is never moved), replies "Pi shutting down, wait ~20 s before unplugging" (all pages get `{"t":"shutting_down"}` and a banner), then after 1 s writes `/run/g5-panel/poweroff` (`G5_POWEROFF_FILE`). `g5-poweroff.path` (root) sees it and starts `g5-poweroff.service` = `systemctl poweroff`. The panel stays unprivileged (NoNewPrivileges, no sudo, no polkit). After that only stop / status pass (503). 503 "not set up" when the folder is missing (off the Pi, or before a deploy with the new units).
- While held, the page repeats `drive` (or `motors`) every 100 ms; release sends drive 0 / motors 0 (not stop, so an arm pose holds).
  Window blur, tab hidden or event-stream drop sends a full stop. Gamepad: nothing is sent unless RB is held; a pad
  whose timestamp freezes for 300 ms counts as released. Held keys clear on Cmd and on blur.
- Server speed cap = ONE setting `max_speed_pct` (default **100 %**, 2026-11-24): `--max-speed-pct N`, env `G5_PANEL_MAX_PCT`, or robot.toml `[panel] max_speed_pct`. At 100 %: motors +-10000, drive +-1000 mm/s, +-360 deg/s (scaled down with the setting). Sliders start low (25 %). No refresh for 300 ms -> the panel
  sends motors 0 / drive 0. The driver's page closing sends a full stop and frees the seat, EXCEPT during an AUTO run (design decision): the run
  goes on under robotd/ESP32 safety and any open page's STOP still ends it. Under that: robotd
  (motors 500 ms, Drive ttl 300 ms) and the ESP32 500 ms watchdog. An active leg ends on its own limits (timeout, max distance, front stop).
- Only an allow-list of commands passes; fields are re-built and range-checked (grab: optional `dry` true/false only; legs: kind/side/stop type, 
  timeout <= 60 s, turn +-360 deg, speed <= the drive cap; params: dotted keys, finite number or bool). Viewers may send only status, stop,
  leg_abort, run stop, runs, params and the interlocks query.
- Network: listens on 127.0.0.1 + the Pi's Tailscale IP only (`--bind auto`, the default; the Tailscale address is added
  as soon as tailscaled has one). Only loopback and Tailscale (100.64.0.0/10, fd7a:115c:a1e0::/48) clients are served
  (campus Wi-Fi does not isolate clients). `G5_PANEL_ALLOW=any` + `G5_PANEL_BIND=0.0.0.0` opens it to the LAN.
- Host header must be g5-robot, g5-robot.*.ts.net, a loopback/Tailscale IP, localhost, or a name in `G5_PANEL_HOSTS`
  (comma list): blocks DNS-rebinding pages. POSTs need `Content-Type: application/json` and a same-origin, allowed `Origin`.
- Limits: 10 s idle timeout per connection; above 32 connections only `POST /api/stop` is served; 8 event streams; 2 camera
  streams. The page opens ONE event stream per browser (leader tab, relayed to other tabs over BroadcastChannel; the
  tab that drives takes the stream so closing it stops the robot), so many tabs can't use up the browser's 6 connections.
- robotd slow or gone: only status/stop/run stop/runs/params/interlocks query are retried. Anything else is sent at most
  once: 503 "not sent" (never written) or 504 "NOT resent: it may have run, check the status".

## HTTP API (g5panel.py)
| Path | What |
|---|---|
| `GET /`, `/<file>.js`, `/<file>.css` | page files from `web/` (test files are not served). If `web/` is missing: a fallback page with STOP only. |
| `GET /events?client=ID` | SSE: every robotd line, plus `panel` (robotd up/down, driver, `robotd_api`), `panel_note`, `panel_cmd`, 1 Hz `status`. |
| `POST /api` | header `X-G5-Client: ID`, body = one robotd command; reply = robotd's, or `{"t":"sent"}` when it said nothing. 400 bad, 403 view-only / bad Host, 503 robotd down or not sent, 504 sent but no answer (not resent). |
| `POST /api/stop` | header `X-G5-Client`, no body. stop + run stop on the STOP connection; reply = stop reply + `run`. |
| `POST /api/claim` | take the driver seat if free (no driver, its page closed, or idle 15 s with nothing moving). |
| `POST /api` `{"t":"shutdown"[,"force":true]}` | Turn off Pi (see Safety): 200 `{"t":"shutdown","ok":true,"msg","stop"}`, 409 `run_active`, 403 view only, 503 not set up. |
| `POST /api` `{"t":"release"}` | Let go bottle (driver seat): runs robot.toml `[arm] release_sequence` (or its `dry_*` twins after a dry grab) as one `arm` command per pose (teach speed rule, ramp >= the pose's `duration_ms`, then ramp + `settle_ms`), panel-side. Only when all six joints are ON, not ramping, within 15 us of the last pose of `grab_sequence` / `dry_grab_sequence`. 200 `{"t":"queued","cmd":"release","dry","steps":[names]}`; 409 not holding / unknown / limp / moving / already running / auto or assisted run; 403 view only; 503 model, plan, pose or pulse problem (or shutting down). SSE `{"t":"release","state":"started"\|"step"\|"done"\|"failed",...}`; `panel` carries `release_active`. STOP, shutdown, a run start, a robotd error or another arm move stops it (no further commands). |
| `GET /health`, `/ping` | `{ok, robotd, driver, robotd_api}` (driver = a short salted tag, never the client ID); `{"t":"pong","ts"}` for the RTT pill. |
| `GET /power` | Pi power snapshot (`available:false` off the Pi). |
| `GET /camera/stream.mjpg`, `/camera/snapshot.jpg` | proxy to `$G5_VISION_HTTP` (default http://127.0.0.1:8091); 503 JSON with the fix when vision is down. |
| `GET /runs/<id>.tar.gz`, `/runs/<id>/meta`, `/runs/<id>/events?max=N` | from `$G5_RUN_DIR` (default /var/lib/g5/runs); events = all non-telemetry lines + every Nth telemetry line. |
| `GET /arm_model.json` | the arm model for the Arm tab: `$G5_ARM_MODEL`, else `../config/arm_model.json` next to the panel (Pi: `/opt/g5/config/arm_model.json`, shipped by `pi-deploy`), else the repo's `config/arm_model.json`. Header `X-G5-Arm-Model` = the file used. 404 with the paths tried when there is none. `ETag` (sha1); `If-None-Match` with the same tag gets 304. |
| `GET /arm_teach` | saved arm positions (oldest first) + the arm state + speed rule: `{"t":"arm_teach","file","positions":[{id,name,note,ts,us:[6 by channel],us_by_joint,saved_by}],"skipped","state":arm_state,"rate_deg_s":30,"us_per_deg"}`. Viewers allowed. |
| `POST /arm_teach` | `{"name":1-40 chars,"note":0-200}` (X-G5-Client, same-origin JSON like /api; no driver seat needed): saves the panel's CURRENT COMMANDED pulses (never values from the page). 409 unless all six joints are ON; 503 when the file cannot be written. Broadcasts `arm_teach_changed`. |
| `POST /arm_teach/delete` | `{"id"}`: rewrites the file without it (tmp + fsync + rename). 404 unknown id. |
| `GET /arm_sequences` | robot.toml `[arm]` grab_sequence, release_sequence, stow_pose, wake_order (+ `source`) for the grab preview: `$G5_ROBOT_TOML`, the Pi's live `../config/robot.toml`, else the repo's. |
| `POST /arm_trial` | **loopback only** (a script on the Pi), no `Origin` header (web pages refused), `Content-Type: application/json`. Re-broadcast to every page as an SSE line; never sent to robotd, needs no driver seat. See below. |
| `GET /params/baseline` | robot.toml as in git, flattened: `$G5_PARAMS_BASELINE`, `/opt/g5/config/robot.git.toml`, `git show HEAD:config/robot.toml`, or the repo file. |

## Arm tab live feed
What the Live view uses (all read-only, all already on the panel's event stream):
| Signal | What it gives | Limits |
|---|---|---|
| `panel_cmd` lines | `arm` (6 pulses by channel, ramp `duration_ms`), `servo` (one channel, no ramp), `stop` (limp), `grab` (robotd macro: shown as unknown) from ANY panel page | refused commands (error reply) are ignored |
| `grab` lines from robotd (runctl.rs) | `{"t":"grab","state":"step","step":i,"of":n,"pose":name,"us":[by channel],"duration_ms","dry"}` per grab-macro step (wake steps included), plus started / done / failed | step/held flags come from the pose name in arm_model.json |
| `run_log` "arm pose NAME [6 pulses by channel] (grab step i/n, ramp D ms ...)" | poses the runner sends without a grab event (stow at run start); skipped within 1.5 s of a grab event (same move) | ramp time only when logged, else drawn as a jump |
| ESP32/robotd `log` "grab step NAME ..." | fallback shape: pulses from the model's pose NAME | |
| `arm_trial` lines (POST /arm_trial) | each armtrial.py step: pulses by joint name, ramp time, step number, name, say text | only what the script reports |
| ESP32 log `pca9685 check: ... \| chN Some(ticks) want ticks` | what the PCA9685 really holds after each move (us = ticks x 19988 / 4096) | robotd forwards ESP32 logs, but the ESP32 cuts log text to 120 bytes (protocol `LOG_TEXT_LEN`), so only **ch0 (base)** arrives |
| telemetry `status` bit 8 (SERVOS_ON) | off = limp (STOP, watchdog, ESP32 reset) | ignored for 700 ms after a command (the ESP32 enables /OE on the first ramp step) |
| `ack` for arm/servo not Ok | ESP32 refused: position unknown | |
Not seen: arm commands another robotd client sends without posting /arm_trial (robotd records them as `{"t":"cmd"}` events but does not push those to API clients: `pi/rust/crates/robotd/src/api.rs`, `Event::Sent(_) => None`). Forwarding `Event::Sent` for `arm`/`servo` to clients that subscribed to logs would make every arm command visible.
The live arm starts LIMP / unknown and goes back to it on STOP (any page, or Space/Esc here), a servos-off telemetry bit, an ESP32 refusal, or armtrial's limp. From limp the firmware jumps each servo straight to its first target (no ramp): the view does the same.

**Hook for scripts on the Pi** (armtrial.py `tell_panel()` does this after each step it sends):
```
POST http://127.0.0.1:8090/arm_trial
Content-Type: application/json
{"t":"arm_trial","step":2,"name":"reach","say":"Arm reaches out level.",
 "us_by_joint":{"base":2100,"shoulder":2400,"elbow":1930,"wrist":1500,"wrist_roll":850,"gripper":500},
 "duration_ms":3000}
```
- `us_by_joint`: joint names from robot.toml `arm.joint_names`; each 0 (that joint limp) or an integer 400..2700. `null` (or name "limp") = the arm went limp.
- `step` integer 0..999 or null; `duration_ms` 0..65535; `name` up to 40 chars; `say` up to 300.
- Reply 200 `{"t":"ok","pages":N}`; 400 bad field (message says which); 403 not loopback or has an Origin header; 413 over 4 KB; 415 not JSON.
- The pages receive `{"t":"arm_trial", step, name, say, us_by_joint, duration_ms, ts}` (kept in the backlog, so a page opened later shows the last step).
- Who may call it: anything running ON the Pi (loopback). From the Mac: `ssh g5-robot curl ...` (Tailscale clients get 403). It is display only: nothing reaches robotd.
- Example: `curl -s -H 'Content-Type: application/json' -d '{"t":"arm_trial","step":0,"name":"ready","say":"Arm stands up.","us_by_joint":{"base":2100,"shoulder":1500,"elbow":1930,"wrist":1500,"wrist_roll":850,"gripper":500},"duration_ms":3000}' http://127.0.0.1:8090/arm_trial`

## Arm teach (Arm tab, Teach mode)
Pose the arm joint by joint from the page and save good positions (2026-11-25). The panel server owns the arm state:
- Per channel (ch0 base, ch1 shoulder, ch2 elbow, ch3 wrist_roll, ch4 wrist pitch, ch5 gripper): **on** (commanded pulse + ramp), **limp** or **unknown**. Start = unknown.
  Updated by every arm/servo command the panel forwards (Test tab too), every STOP path (button, Space/Esc, /api stop, driver page closed) = all limp, robotd grab step pushes, POST /arm_trial, telemetry SERVOS_ON clear (> 0.7 s after a command) = all limp, SERVOS_ON set while the panel powered nothing = unknown (another program moved the arm), an ESP32 arm/servo ack that is not Ok = unknown, robotd connection lost = unknown. Every change goes to the pages as SSE `{"t":"arm_state","state":[6],"us":[6],"last_us":[6],"moving_until","why","ts"}` (also sent to each new event stream).
- `/api` `{"t":"teach_joint","ch":0..5,"us":0|min_us..max_us,"wake":bool,"duration_ms"?}` and `{"t":"teach_pose","us":[6],"duration_ms"?}` (driver seat; run guard as for arm) become ONE robotd `arm` command that carries the current pulse of every ON joint and 0 for limp ones. **A limp joint gets a pulse only from teach_joint with wake: true** (it jumps there at full speed: the firmware has no start position for a limp servo); otherwise 409 "press Wake". Any unknown joint: 409 "press STOP first". teach_pose (Go to) needs all six ON. Limits from config/arm_model.json (400 outside). Ramp time is raised to keep every joint at <= 30 deg/s (11.111 us/deg) from where the panel estimates it is now (interpolated ramp), at least 200 ms, so a slider drag never snaps. Reply = robotd's + `arm_state` + `sent`; the sent arm command is broadcast as `panel_cmd` (the live sim follows it).
- Saved positions: `$G5_TEACH_FILE`, default `/var/lib/g5/arm-teach.jsonl` (owned by the service user; no systemd change). Pull them from the Mac: `ssh g5-robot cat /var/lib/g5/arm-teach.jsonl` or `curl http://g5-robot:8090/arm_teach`.
- Commands robotd clients send without telling the panel (joint.py, nudge.py) are not seen; the SERVOS_ON check turns the state unknown when that powered the arm from limp.

## Tests (Mac, no hardware)
- `just pi-panel-test`: fake robotd socket (passthrough, allow-list, clamps, 300 ms motors/drive expiry, single driver,
  viewer rules, legs/run/interlocks/param checks, SSE, reconnect, page files, runs download/meta/events, baseline,
  camera proxy against a fake g5-vision), then the real robotd with a missing serial port (every v1 command answered).
- `just panel-js-test`: `node --check` of every web/*.js + node tests of the page logic (expo, ramp, RTT clamp, legs,
  dead-reckoning, params diff, Arm tab FK / clearance / ramps / live state against `web/test_arm_model.json`; `test_arm_parity.cjs`: every pose's joint points, tip and grip point within 0.5 mm of armgeo.py; `test_armteach.cjs`: teach rules).
- Teach server tests: `python3 pi/panel/test_g5panel.py ArmStateUnitTests ArmTeachTests` (wake guard, unknown/limp tracking, ramp speed rule, save/list/delete).
- Screenshots / overflow check of every tab: a fake panel + headless Chrome (pi/panel/smoke/serve_fake.py with G5_TEACH_FILE and G5_ARM_MODEL set).
