# Mechanical design

This folder holds the CAD files of every 3D-printed part on the finished robot, as it ran in the maze.

![CAD render of the as-built robot](../media/renders/render_iso.png)

*CAD model of the as-built robot (a render, not a photo).*

## What is on the robot

The robot is a two-wheeled differential-drive base with a swivel caster. Its body is built from 39 printed part files, all printed in PETG, in black and white. Two stacked decks carry the motors, battery, arm base and electronics; a nose cowl, two side wings, a battery hatch, a rear cover and a tail panel close the body; small white stripes and trim clip on top. Three time-of-flight (ToF) distance sensors sit in printed carriers at the front, left and right. The camera sits in a printed "radar dish" mount that rises through the right wing. The design was first released as "rc5" (release candidate 5) and printed; after testing, several parts were redesigned and reprinted (see Fix history). The files here are the parts that are on the robot now. Superseded versions are not included.

## Folder map

| Path | What it is |
|---|---|
| `parts/` | One STEP (editable CAD solid) and one STL (mesh for slicing) per printed part, 39 of each. Units mm. Each file is in its print orientation (the face that goes on the print bed is at the bottom). |
| `assembly/robot_as_built.glb` | CAD assembly of the as-built robot. Opens in any glTF viewer (for example the Windows 3D Viewer or an online glTF viewer). |
| `drawings/tail_v2_drill_template.pdf` | 1:1 paper template for the two 3.4 mm holes drilled in the lower deck for the tail v2 screws. Print at 100 %, check the 100 mm scale bar. |
| `../media/renders/` | CAD renders of the as-built robot (see Renders below). |
| `../bom/printed-parts.csv` | The part table below as a spreadsheet. |
| `../bom/fasteners.csv` | Screws, nuts and other fasteners. |

## Printed parts

Mass is the slicer's estimate for PETG, as recorded in the team's parts list; parts were not weighed. Where that list gives one mass for a group of parts, the group total is shown in brackets.

| Part | File | Version | Colour | Material | Qty | Mass (g) |
|---|---|---|---|---|---|---|
| Lower deck: motors, caster, battery, arm base | `lower_deck.step` / `.stl` | rc5 | black | PETG | 1 | 208.9 |
| Upper deck: electronics boards | `upper_deck.step` / `.stl` | rc5 | black | PETG | 1 | 139.3 |
| Rear cover | `rear_cover.step` / `.stl` | rc5 | black | PETG | 1 | 119.8 |
| Nose cowl | `nose_cowl_v2.step` / `.stl` | v2 | black | PETG | 1 | 118.8 |
| Left wing | `wing_L_v2.step` / `.stl` | v2 | black | PETG | 1 | (pair: 95.3) |
| Right wing | `wing_R_v2.step` / `.stl` | v2 | black | PETG | 1 | (pair: 95.3) |
| Battery hatch | `battery_hatch_v3.step` / `.stl` | v3 | black | PETG | 1 | 35.1 |
| Left wing stripe | `stripe_wing_L_v2.step` / `.stl` | v2 | white | PETG | 1 | (4 trim parts: 13.3) |
| Right wing stripe | `stripe_wing_R_v2.step` / `.stl` | v2 | white | PETG | 1 | (4 trim parts: 13.3) |
| Left headlight half | `headlight_L_v2.step` / `.stl` | v2 | white | PETG | 1 | (4 trim parts: 13.3) |
| Right headlight half | `headlight_R_v2.step` / `.stl` | v2 | white | PETG | 1 | (4 trim parts: 13.3) |
| Tail diffuser | `tail_diffuser_v2.step` / `.stl` | v2 | black | PETG | 1 | 55.0 |
| Front ToF sensor carrier | `tof_pod_front_v2.step` / `.stl` | v2 | black | PETG | 1 | 14.1 |
| Camera mount core (holds the camera) | `radar_core.step` / `.stl` | v2 (radar dish) | black | PETG | 1 | (8 camera parts: 36.4) |
| Camera mount yoke | `radar_yoke.step` / `.stl` | v2 (radar dish) | black | PETG | 1 | (in camera set) |
| Camera mount left skirt | `radar_skirt_L.step` / `.stl` | v2 (radar dish) | black | PETG | 1 | (in camera set) |
| Camera mount right skirt | `radar_skirt_R.step` / `.stl` | v2 (radar dish) | black | PETG | 1 | (in camera set) |
| Radar dish back | `radar_dish_back.step` / `.stl` | v2 (radar dish) | black | PETG | 1 | (in camera set) |
| Radar dish rim | `radar_dish_rim.step` / `.stl` | v2 (radar dish) | white | PETG | 1 | (in camera set) |
| Radar dish rim pins (set of 4) | `radar_rim_pins.step` / `.stl` | v2 (radar dish) | white | PETG | 1 (set of 4 pins) | (in camera set) |
| Radar whip antenna (trim) | `radar_whip.step` / `.stl` | v2 (radar dish) | white | PETG | 1 | (in camera set) |
| USB pod | `usb_pod.step` / `.stl` | rc5 | black | PETG | 1 | 16.4 |
| Left motor mount | `motor_mount_L.step` / `.stl` | rc5 | black | PETG | 1 | (pair: 16.0) |
| Right motor mount | `motor_mount_R.step` / `.stl` | rc5 | black | PETG | 1 | (pair: 16.0) |
| Left wheel hub | `hub_L.step` / `.stl` | rc5 | black | PETG | 1 | (pair: 10.4) |
| Right wheel hub | `hub_R.step` / `.stl` | rc5 | black | PETG | 1 | (pair: 10.4) |
| Caster saddle | `caster_saddle.step` / `.stl` | rc5 | black | PETG | 1 | 9.8 |
| ESP32 board clamp | `esp32_clamp.step` / `.stl` | rc5 | black | PETG | 1 | 8.8 |
| Left ToF sensor pod | `tof_pod_left.step` / `.stl` | rc5 | white | PETG | 1 | (pair: 13.8) |
| Right ToF sensor pod | `tof_pod_right.step` / `.stl` | rc5 | white | PETG | 1 | (pair: 13.8) |
| Arm base ring (trim) | `arm_ring.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Hatch stripe | `stripe_hatch.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Left roof stripe | `stripe_roof_L.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Right roof stripe | `stripe_roof_R.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Spine stripe | `stripe_spine.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Power switch bezel | `switch_bezel.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Tail bar (trim) | `tail_bar.step` / `.stl` | rc5 | white | PETG | 1 | (7 trim parts: 21.5) |
| Left wheel blade (trim over tyre) | `wheel_blade_L_v2.step` / `.stl` | v2 | white | PETG | 1 | (pair: 5.5) |
| Right wheel blade (trim over tyre) | `wheel_blade_R_v2.step` / `.stl` | v2 | white | PETG | 1 | (pair: 5.5) |

Count: 39 part files, each printed once. The radar dish rim and its set of 4 pins are two files; a list that counts them as one item gives 38.

## Fix history (rc5 to the robot as built)

The two items marked "before printing" were changed in the design before the rc5 parts were printed. The rest replaced printed rc5 parts.

| Change | Why | What changed |
|---|---|---|
| Motor mount hole fix (before printing) | The first hole pattern missed the motor's threaded holes. | Screw holes moved to the pattern on the motor maker's drawing. |
| Wheel hub floor (before printing) | The M4 nut could fall out through the wheel. | A 1.0 mm floor over the nut slot; spoke slots 5.0 mm deeper. |
| Body v2: nose cowl, wings, wing stripes, headlight halves | The wings fell off; the cowl's outside faces printed against the bed; the headlight ends flexed. | Cowl printed upright; each wing held by 2 x M3x12 screws into nuts; headlight pegs moved to the wings. |
| Battery hatch v3 | The rc5 hatch (held by crush ribs) came off at every battery change. A hatch v2 with screws and heat-set inserts was printed and dropped the same week. | Snap-in hatch, no screws, no drilling. |
| Tail v2 | Nothing held the rc5 tail down; it could slide out the back. | Two blocks with captive M3 nuts under the deck; 2 x M3x12 through two 3.4 mm holes drilled in the lower deck with the drill template. A later tail v3 was designed but not printed. |
| Front ToF carrier v2 | The rc5 carrier joined its screws through a 1.6 x 6 mm neck (FE stress about 320 MPa at a 20 N push). | Screw ear and foot joined into one plate, plus a rib behind the cowl's bumper wall (about 25 MPa at 20 N). Same screws and sensor position. |
| Wheel blades v2 | The tabs joined the blade through a single printed layer. | A 1 mm straight strip along the body-side edge joins tabs and blade in every layer (about 43 times lower peak stress in FE). |
| Camera mount v2 ("radar dish", 8 parts) | The rc5 mount held the camera with only 2 of its 4 screws, and the ribbon cable route was poor. | Camera held by 4 x M2x10; ribbon cable routed down to the Raspberry Pi; dish, yoke, skirts and whip form the outer shell. |

## Print settings

What the project records:

- Material: PETG for every part.
- Printers: Bambu Lab H2D (black parts) and H2S (white parts).
- Slicer: OrcaSlicer 2.5.0 with Bambu profiles, 0.4 mm nozzle, 0.20 mm layer height ("0.20 mm Standard" preset), textured PEI plate.
- PETG nozzle temperature: 245 C (from the PETG plates of the rc5 release).
- Supports: off for all parts except the nose cowl v2 and the wings v2, which print with supports (remove them under the cowl and inside the wings before fitting). Print the radar yoke with a brim.
- Wall count, infill and bed temperature: not recorded beyond the preset name. Several of the saved slice files used PLA presets, while the parts were printed in PETG, so the exact printer settings used for each PETG print are not recorded.

## Renders

All images are renders of the CAD assembly, not photos. 2400 x 1800 px.

| File | View |
|---|---|
| [`render_iso.png`](../media/renders/render_iso.png) | Three-quarter view from the front left, covers on, arm in the drive rest pose |
| [`render_side.png`](../media/renders/render_side.png) | Side view (orthographic), front to the right |
| [`render_top.png`](../media/renders/render_top.png) | Top view (orthographic), front up |
| [`render_grab.png`](../media/renders/render_grab.png) | Arm reaching a bottle on its 213 mm stand. Illustrative: bottle and stand are plain cylinders, the bottle size is an estimate, and the stand is drawn 60 mm wide while the real stand is a canister about 105 mm wide |
| [`render_exploded.png`](../media/renders/render_exploded.png) | Exploded view: chassis and drive, lower deck, upper deck, sensors and camera, body covers, arm |
| [`render_covers_off.png`](../media/renders/render_covers_off.png) | Same view as render_iso with the body covers hidden, showing the decks and wiring |

Overall size of the CAD model: 340 mm long, 302 mm wide, 157 mm high without the arm; 390 mm high with the arm in the drive rest pose. Measured from the CAD model, not from the robot.

## Fasteners

All screws, nuts and inserts are listed in [`../bom/fasteners.csv`](../bom/fasteners.csv).

## Known model limits

- The CAD shows a Raspberry Pi 4. The robot carries a Raspberry Pi 3B+, which has the same footprint class.
- CAD wires are idealised strips, and the CAD shows the planned perfboard. The real wiring is a solderless breadboard with jumper leads.
- The arm's forearm in the CAD is 96.5 mm long and drawn as bracket links; the real forearm is a bare aluminium tube between two servo blocks and measures 125 mm.
- The CAD wheel hubs are drawn mid grey; the real wheels are grey foam wheels with plastic hubs, so tyre and hub shades differ a little.
- The renders in `../media/renders/` are CAD renders, not photos.

## Not recorded

- Which hatch stripe sits on battery hatch v3: the rc5 stripe (shipped here as `stripe_hatch`) or the stripe printed with hatch v2. The body v2 build notes say to reuse the rc5 stripe.
- Whether the heat-set insert holes for the dropped hatch v2 were drilled in the lower deck.
- The robot's mass on a scale.
