# Dashboard manual

The dashboard is a web page served by the robot's Raspberry Pi on port 8090. It shows the robot's state and has every control the team used: runs, driving, camera and Pi status.
To open it, first connect to the robot as described in [TA-GUIDE.md](TA-GUIDE.md), then browse to http://g5-robot:8090 (or the address your route gives).

The screenshots were taken from the dashboard running against the simulator ([SIMULATOR.md](SIMULATOR.md)), so they show a live link, real telemetry and recorded runs, but no camera picture and no Pi power readings (the simulator has neither).

## 1. Safety first

- **STOP** is the red button in the header. The Esc key and the Space bar also press STOP, unless the cursor is in a text box. STOP works from any browser that has the page open, even a view-only one.
- STOP turns the motors off, aborts the current leg, and makes the arm servos limp. The arm then drops what it holds, so the bottle falls. Keep hands and the bottle clear of the gripper.
- For motor tests in the Test tab, lift the robot so the wheels are off the ground.
- An AUTO run keeps going if the driver's page closes. STOP from any open page ends it. In manual, assisted or idle, closing the driver's page does a full stop by itself.
- If a red "STOP NOT CONFIRMED" message appears, the robot did not confirm the stop. Cut the battery power.
- To power down, use "Turn off Pi" in the Pi + link tab, then wait about 20 s before you unplug the Pi.
- Watchdogs: if messages stop, the robot stops by itself. The chain is: panel 300 ms, robot daemon (robotd) 500 ms motor deadman plus a 300 ms time-to-live on each drive command, ESP32 motor board 500 ms.

## 2. The header and the driver seat

![Header and Run tab, nobody in the driver seat](images/panel_viewonly.png)

The header stays at the top of every tab. Its status pills show: robotd (the robot daemon on the Pi), link (Pi to ESP32), motors, servos, run state, and your seat ("view only", "seat free" or "you drive"; in the screenshot nobody drives, so it reads "seat free (first command takes it)"). The **more** button shows the rest: page stream, watchdog, telemetry age, firmware and features. A pill turns red when something is wrong.

Only one browser at a time is the driver. Press **Take control** (or use any control) to take the seat. If the driver is idle for 15 s, another browser can take over. Other browsers are view-only: they see everything and can still press STOP, stop a run and abort a leg.

![Log drawer](images/panel_log.png)

The newest log line runs in the tab bar. The **Log** button opens the log drawer (last 300 lines; a red count shows new errors).

| Control | What it does | Care |
|---|---|---|
| Status pills + more | Show robot health; "more" shows or hides the extra pills | Red pill = check before driving |
| Take control | Makes this browser the driver | Only one driver at a time |
| STOP (or Esc / Space) | Motors off, leg aborted, arm servos limp | The arm drops the bottle |
| Log | Opens or closes the log drawer | None |
| Log: filter, pause, show telemetry | Filter the lines, freeze the view, include telemetry lines | None |
| Log: Clear, Close | Clear the view, hide the drawer | Clear only clears this page |

## 3. Tabs

### Run

![Run tab](images/panel_run.png)

The Run tab starts and watches a maze run. It shows a state banner, the current leg, elapsed time, the red-light wait, the run id, the traffic light and bottle as vision sees them, and a table of legs done. In auto mode the robot drives the whole route by itself. In assisted mode you drive and the robot helps: it waits with "press Next: <step>" before each step. In manual mode you drive. Every run is recorded (see the Runs tab).

| Control | What it does | Care |
|---|---|---|
| Mode (auto / assisted / manual) | Picks how the run is driven | Auto: the robot drives itself |
| Route | Route name (default "default") | Use "default" for the maze |
| Label | Free text saved with the run | None |
| Start run | Starts the run; auto asks to confirm | Robot moves. Clear the maze first |
| Pause / Resume | Holds and continues the run; the paused bar also has Resume | Resume moves the robot |
| Next (key N) | Assisted mode: run the next leg (key works while the Run tab is shown) | Robot moves |
| Stop run | Ends the run | Any browser can press it |
| Legs done table + Clear | Lists finished legs; Clear empties this page's table only | None |

### Drive

![Drive tab](images/panel_drive.png)

The Drive tab is one screen to run the robot by hand: the live camera (button to turn it on or off), status lights over the picture (robot, Wi-Fi, arm state, front distance), a hold-to-move pad and four arm buttons. Keys work only while this tab is open. A slow link halves the speed; a bad link stops the robot.

| Control | What it does | Care |
|---|---|---|
| Camera on/off | Shows or hides the live picture | Needs the vision service on |
| Hold-to-move pad (forward, back, turn left, turn right) | Drives while held; letting go brakes smoothly | Motors |
| Keys W/S (or Up/Down) forward/back, A/D (or Left/Right) spin | Drive while held; W+A / W+D and S+A / S+D steer an arc like a car; W+S or A+D cancel; hold Shift = 40 % speed and turn | Only while the Drive tab is open and no text box has focus; Cmd clears held keys |
| STOP (top bar), keys Space / Esc | Stops motors and legs at once, servos go limp | Always available |
| Drive speed drawer: Slow / Normal / Fast | 120 / 200 / 400 mm/s (turn 60 / 90 / 150 deg/s) | Start on Slow |
| Rest pose (shows "Wake arm to Rest pose" when limp) | Moves the arm to its balanced rest pose, folded back over the robot (slow move); a limp arm is woken joint by joint | Arm moves |
| Pick up bottle | Grabs the bottle and lifts it into the carry pose; drive is locked while it runs | Drive up to the bottle first; STOP still works |
| Let go bottle | Sets the held bottle down in front of the robot, opens the jaws, returns to Rest | Only while holding |
| Drop on floor | Lowers the held bottle to the floor in front of the robot, opens the jaws, returns to Rest | Only while holding |
| Practice grab (no bottle) | Runs the same arm steps in place; the wheels never move | Arm moves |
| Turn off Pi | Stops the robot (servos limp), then shuts the Pi down | Arm goes limp; wait ~20 s before unplugging |

![Drive tab, Advanced drawer open](images/panel_drive_advanced.png)

The collapsed **Advanced** drawer holds the rest:

| Control | What it does | Care |
|---|---|---|
| Link readout | Shows link quality and why (slow link = half speed) | Readout only |
| Speed slider (50-1000 mm/s, default 200) and Turn slider (30-360 deg/s, default 90) | Top speed and turn rate for the pad, keys and gamepad | Motors |
| Wheel buttons Left fwd / Left back / Right fwd / Right back + Wheel duty slider (5-100 %, default 25) | Spin one motor directly while held | Wheels off the ground |
| "How keys and braking feel" (collapsed note) | Explains ramps, braking and key combinations | Text only |
| Safety switches: Red light auto-stop, Too-close stop | Turn these safety stops on or off (link-loss stop is always on) | Off removes a safety stop |
| Follow wall to next turn (+ stop at front wall, 80-1000 mm, default 250) | Runs one wall-following leg | Robot drives itself; any drive input aborts the leg |
| Turn left 90 / right 90 / 180 | Runs one turn leg | Robot moves |
| Straight (distance 20-3000 mm, default 300, gyro heading hold), Back 150 | Drives a set distance forward, or backs up 150 mm | Robot moves |
| Scan aim | Sweeps +-12 deg on the front ToF (time-of-flight distance sensor) and turns to the closest object within 800 mm | Robot turns |
| Abort leg | Stops the current leg | Any browser can press it |
| Record box: label field + Start recording / Stop recording | Labels the drive-session recording so it is easy to find in Runs | None |
| Gamepad (standard mapping) + Expo slider (0 = linear, 1 = x², default 1) | Left stick Y = forward/back, right stick X = turn; hold RB = deadman (nothing is sent without it); B or Start = STOP | Release RB to stop; after a STOP release RB and press it again; a frozen or unplugged pad stops the robot |

### Camera

![Camera tab, vision service off](images/panel_camera.png)

The Camera tab shows the robot camera full size. The picture appears only when the vision service is running on the Pi (see [TA-GUIDE.md](TA-GUIDE.md#camera)); otherwise the tab says the service is off. The screenshot comes from the simulator, which has no camera service, so it shows this camera-off state: an "error" pill and the message "camera service not reachable". On the robot, start the vision service and the picture appears here. The camera is released when you leave or hide the tab.

| Control | What it does | Care |
|---|---|---|
| Live view checkbox | Turns the live picture on or off | Needs the vision service on |
| Snapshot | Takes one still picture; a "save snapshot" link then appears | None |
| State pill (off / live / error) | Shows the camera state; "error" means the vision service is not running | Start it as in TA-GUIDE.md |

### Pi + link

![Pi + link tab](images/panel_pi.png)

The Pi + link tab is read-mostly. (In the screenshot, taken in the simulator, the power box says "not on the Raspberry Pi"; on the robot it shows the readings.) It shows Pi power every 3 s (under-voltage now or ever, throttling, temperature, clock, core voltage) and the link state: robotd and API version, ESP32 link, protocol match, firmware, features, whether parameters were pushed, IMU, the too-close veto and frame counters.

| Control | What it does | Care |
|---|---|---|
| Power and link readouts | Update by themselves | Under-voltage: check the Pi power bank |
| Turn off Pi | Shuts the Pi down (asks to confirm; forces it if a run is active) | Arm goes limp; wait ~20 s before unplugging |

### Runs

![Runs tab](images/panel_runs.png)

*Screenshot from the simulator: a short auto run stopped with STOP after four legs. "Git rev" is the commit of the team's working repository that the robot program was built from (a plain short hash; it is not a commit of this shared repository).*

The Runs tab lists every recorded run on the Pi (auto, assisted, manual and free-driving recordings) with its id, mode, label, start time, duration, result and size. **View** opens one run: its details and legs table on the left, and a replay on the right with the dead-reckoning trajectory, the ToF distances over time (red band = waiting for the light) and a time scrubber that shows encoders, ToF, yaw, motors and position at that moment. The replay uses the live wheel and track values from robot.toml. The screenshot shows example runs with synthetic data.

| Control | What it does | Care |
|---|---|---|
| Refresh | Reloads the run list | None |
| View | Opens the run details, legs and replay | None |
| Download | Saves the run's recording file to your computer | None |
| raw meta.json | Shows the run's raw metadata | None |
| Replay scrubber | Moves through the run in time; the readouts below follow it | None |

### Calibration

![Calibration tab](images/panel_calibration.png)

The Calibration tab shows every key in the robot's live configuration (robot.toml on the Pi), grouped by section (arm, bottle, drive and so on), with the live value, the baseline value from git and an edit box. The header shows the live and baseline file, the save state and how many keys differ from the baseline.

| Control | What it does | Care |
|---|---|---|
| Reload values | Reads the values again from the robot | None |
| Save to robot.toml | Writes the live values to robot.toml on the Pi (keeps a backup) | Changes the robot's stored settings |
| Reload from file | Loads robot.toml again into the robot | Unsaved live edits are lost |
| filter keys, only differences | Shows only matching keys, or only keys that differ from the baseline | None |
| Expand all / Collapse all | Opens or closes all sections | None |
| Edit box or "on" checkbox + Set | Changes one live value | Takes effect on the robot at once; wrong values change how it drives. Not kept until Save |

### Arm: Teach

![Arm tab, Teach mode](images/panel_arm_teach.png)

The Arm tab has two modes, picked with the **Teach** and **Plan (sim)** buttons. Teach moves the real arm one joint at a time. Each of the six joints (base, shoulder, elbow, wrist pitch, wrist roll, gripper) has a card with its servo channel, its state (LIMP or live), the target in microseconds and the angle. A limp joint is woken at the slider value, and the wake jumps at full speed, so set the slider close to where the joint is before you wake it. On the left are the camera and a side view of the arm (blue = last command, outline = sliders).

| Control | What it does | Care |
|---|---|---|
| Teach / Plan (sim) | Switches between the real arm and the simulation | None |
| LIMP ALL (STOP) | Makes every arm servo limp | The arm drops what it holds |
| Wake all (one at a time) | Wakes each joint in turn at its slider value | Arm moves; joints jump to the slider value |
| Slider, -50 / -10 / +10 / +50 (gripper -25 / +25) | Sets the joint target | A live joint moves |
| Wake at ... | Wakes this one joint at the slider value | Joint jumps at full speed |
| camera checkbox | Shows or hides the camera picture | Needs the vision service on |
| Save this position: name, quick names (ready, reach, lower, close, lift, carry, set down, open, back off), note, Save | Saves the current joint values as a named pose | Save works only when all six joints are awake |
| Saved positions: Go to | Moves the arm to a saved pose | Arm moves; wake all joints first |
| Saved positions: Delete | Deletes a saved pose | None |

### Arm: Plan

![Arm tab, Plan (sim) mode](images/panel_arm_plan.png)

Plan (sim) is simulation only: nothing here moves the arm. It shows a 3D model of the robot and arm, the live arm (solid) and the planned arm (ghost), and steps through the grab sequence from robot.toml (close, lift, carry, then lower, set down, open, back off). For each step it lists the time and a clearance check against the robot body and the floor; red marks a pose closer than the clearance. The model is read from arm_model.json on the Pi.

| Control | What it does | Care |
|---|---|---|
| 3D / Side / Top / Front | Picks the view; drag turns, wheel zooms, shift-drag moves, double-click resets | None |
| live arm, plan arm (ghost), bottle | Show or hide each layer | None |
| Reload model | Reads the arm model again | None |
| show (list) | Picks what to step through, for example the grab sequence | None |
| Back / Play / Step / To start, speed | Step or play the sequence in the simulation | Sim only |
| Try a pose sliders | Move the simulated arm only | Sim only |
| Show pose JSON | Shows the pose values as text | None |

### Test

![Test tab](images/panel_test.png)

The Test tab is for checking parts one at a time: encoders, sensors, servos and (with the probe firmware only) the ESP32 pins. **The motor tests spin a wheel: lift the robot so the wheels are off the ground first.** Servo sliders send when you let go; a slider left unset means limp, and STOP also limps them.

| Control | What it does | Care |
|---|---|---|
| Reset encoders | Sets both encoder counts to zero | None |
| Request sensors | Reads the ToF distances, colour and battery once | None |
| I2C scan | Lists the devices on the I2C bus | None |
| Telemetry Hz + Set | Sets the telemetry rate (0 = on request) | None |
| Zero heading | Sets the current heading to zero | None |
| Gyro calibrate (keep the robot still, 2 s) | Measures the gyro bias | Do not touch the robot for 2 s |
| Ask ESP32 for its params | Shows the parameters the ESP32 holds | None |
| Servo sliders ch 0-5 + limp | Move one arm servo; limp releases it | Arm moves |
| Limp all | Makes every servo limp | The arm drops what it holds |
| Send set ones as arm pose (+ ms) | Moves the set servos together over the given time | Arm moves |
| Channel, us, Send / Limp | Sends one pulse width to any servo channel, or limps it | Arm moves |
| Probe: levels, lowtest, i2c, i2c --all | Read pin levels and scan I2C (probe firmware only) | None |
| Probe: mux sda / scl + mux | Scans the I2C multiplexer on the given pins | None |
| Probe: watch (ms, pull-up) | Watches pins for changes, for example encoder edges | None |
| Probe: motor_pulse gpio, duty %, ms + pulse; buttons 11-14 | Drives one motor pin briefly (max 40 %, 500 ms). Left wheel GPIO 13/14 (MDD3A M2), right wheel GPIO 11/12 (M1), as in [HARDWARE.md](HARDWARE.md). Needs the probe firmware | Spins a wheel: wheels off the ground |

## 4. A typical session

1. Put the robot on the floor with clear space around it. Turn on the battery power switch (it feeds the motors, the servos and the 5 V regulator; the ESP32 is also fed through the Pi's USB cable, so it stays on while the Pi is on; see [HARDWARE.md](HARDWARE.md)) and power the Pi from its power bank.
2. Wait about a minute for the Pi to boot and join the network.
3. Open the dashboard as in [TA-GUIDE.md](TA-GUIDE.md) (http://g5-robot:8090, or http://localhost:8090 through the SSH tunnel).
4. Check the pills: robotd up, link up, watchdog ok. Fix any red pill first (see section 5).
5. Press **Take control**.
6. In the Drive tab, set speed to **Slow** and drive a short way to check the robot moves as expected.
7. If you need vision (traffic light, bottle), start the camera service as in [TA-GUIDE.md](TA-GUIDE.md#camera) and check the Camera tab.
8. In the Run tab, pick **auto**, route "default", and press **Start run** (confirm). Watch the banner and legs table.
9. To stop at any time press **STOP** (or Esc / Space). Use **Pause** and **Resume** to hold and continue a run.
10. Open the Runs tab and press **View** to review the run and its replay.
11. Press **Turn off Pi** (Drive or Pi + link tab) and confirm.
12. Wait about 20 s.
13. Unplug the Pi power bank and the battery.

## 5. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| robotd or link pill red | The Pi does not talk to the ESP32 (USB cable out or ESP32 unpowered) | Check the ESP32 USB cable and the battery, then reload the page |
| Camera shows "error" / "camera service not reachable" | The vision service is off | Start it as in [TA-GUIDE.md](TA-GUIDE.md#camera) |
| Seat pill says "view only", controls do nothing | Another browser is the driver | Press **Take control** (the other driver must be idle 15 s) |
| Red "STOP NOT CONFIRMED" | The robot did not confirm the stop | Cut the battery power at once |
| Page does not load | The dashboard only accepts allowed addresses and host names (default: the Pi itself and Tailscale) | Use the SSH tunnel and http://localhost:8090, see [TA-GUIDE.md](TA-GUIDE.md) |
