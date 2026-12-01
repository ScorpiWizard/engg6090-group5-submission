# Bill of materials

This folder lists what the robot is built from, as it ran in the maze in late November 2026. It has three tables, all plain CSV files that open in any spreadsheet program.

| File | What it holds |
|---|---|
| `printed-parts.csv` | Every 3D-printed part file on the robot: 39 files, all printed in PETG. |
| `purchased-parts.csv` | Bought and kit parts on the robot: boards, sensors, motors, arm, power parts, cables and consumables. |
| `fasteners.csv` | Screws and nuts that hold the printed parts and boards together. |

No purchase amounts, vendors, order details or owners are listed. They were left out on purpose: this folder is about what the robot is made of, not what it took to buy it.

## printed-parts.csv

One row per printed part file that is fitted on the robot.

| Column | Meaning |
|---|---|
| `part` | Part name, matching the file names in the `mechanical/` folder |
| `file_step` | STEP file of the part (for CAD programs) |
| `file_stl` | STL file of the part (for slicers) |
| `version` | Design version on the robot: `rc5` for the original release, `v2` or `v3` for parts redesigned and reprinted after the first build |
| `colour` | Filament colour (black or white) |
| `material` | Filament material (PETG for every part) |
| `quantity` | Number of copies on the robot |
| `mass_g` | Printed mass in grams as estimated by the slicer, not weighed |
| `notes` | Short notes, for example which older part a new version replaced |

The printed set is the rc5 release with these later changes: body v2 (nose cowl, left and right wings, wing stripes and headlights; battery hatch v3, which snaps in), tail v2 (screwed to the deck), front ToF carrier v2, wheel blades v2, and camera mount v2, an eight-part "radar dish" that replaced the single rc5 camera mount. A tail v3 was designed but never printed, so it is not listed.

## purchased-parts.csv

The list comes from the team's parts list of 2026-11-30, checked against the robot software's hardware notes (I2C scans, pin map and test logs from the robot); see "Where the numbers come from" below.

| Column | Meaning |
|---|---|
| `item` | What the part is |
| `model_or_part_number` | Maker part number or model that identifies the product, where it is known |
| `quantity_bought` | Number bought or supplied for the robot. For most parts this is also the number on the robot; for small parts (capacitors, resistors, cables) more were bought than are fitted, and the fitted count was not recorded |
| `status` | `fitted`: on the robot. `assumed`: a part of this kind is fitted but the model shown is assumed. `not recorded`: bought for the robot, but whether it is fitted was not recorded |
| `subsystem` | compute, sensing, drive, arm, power, wiring or consumables |
| `role` | What the part does on the robot |

Parts bought or supplied for the robot are listed; the `status` column says which are known to be fitted. Spares, parts that were swapped out, the custom circuit board that was planned and then dropped, tools, the battery charger and the off-robot computer that serves the bottle detector are not listed.

## fasteners.csv

| Column | Meaning |
|---|---|
| `fastener` | Screw or nut type |
| `size` | Metric size, for example `M3 x 12` (thread diameter x length in mm) |
| `quantity` | Number on the robot |
| `where_used` | Which parts it holds, with the count per place in brackets |
| `count_basis` | `counted from CAD`: counted from the rc5 assembly model. `estimate`: the rc5 count adjusted by hand for the later part changes; nobody counted these on the robot |

## Where the numbers come from

- Printed parts and fasteners: the rc5 CAD release (November 2026) plus the later fix packages for the body, tail, front ToF carrier, wheel blades and camera mount.
- Purchased parts: the team's parts list of 2026-11-30, checked against the robot software's hardware notes (I2C scans, pin map and test logs from the robot).
- Battery: the robot runs a 3S 4000 mAh LiPo. Some older drawings list a smaller pack that is no longer used.

## Estimates and gaps

- Fastener rows with `count_basis` = `estimate` were derived from the design changes, not counted on the robot.
- `not recorded` means the value was never written down. It is left blank on purpose rather than guessed. This covers, among others, the step-down converter model and its set voltage, which resistors are fitted (including any encoder pull-ups), which hub port the servo driver uses, which parts sit on the 5 V side of the level converter, and most wire lengths and cable counts.
- The CAD wires are idealised strips; the real wires were cut and routed by hand, so wire lengths and zip-tie counts from the model do not apply.

## Known differences between the CAD model and the robot

| In the CAD model | On the robot |
|---|---|
| Raspberry Pi 4 Model B, powered by USB-C | Raspberry Pi 3 Model B+, powered by micro-USB from its own 5 V power bank. Same 58 x 49 mm mounting holes, so the printed deck fits both. |
| Perfboard for the power and signal joins | Solderless breadboard with the same connections |
| Adafruit-style TCS34725 colour sensor board | CJMCU-34725 board (same TCS34725 chip) |
| Idealised wire strips | Hand-cut and hand-routed wires |
