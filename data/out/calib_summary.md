<!-- data: REAL -->
<!-- src: data/calib-log/20261124-160348-tof.json, data/calib-log/20261124-161558-tilt.json, data/calib-log/20261124-161933-gyro.json, data/calib-log/20261124-162517-spincal.json, data/calib-log/20261124-162912-wheelcal.json, data/calib-log/robot_toml_calib_lines.txt -->
| Quantity | Value | How measured |
|---|---|---|
| Wheel diameter L / R | 67.52 / 67.93 mm | 2 straight runs (back, forward) over 720-722 mm, front ToF as truth |
| Gyro bias (spin cal.) | 0.0119 deg/s | still period before a 3-turn spin |
| Gyro scale (logged spin) | 0.98107 | gyro 1099.6 deg vs camera/ArUco 1078.8 deg, logged spin not accepted by the tool |
| Track width (logged spin, 69.85 mm wheels) | 277.8 mm | encoder 1135.3 deg vs camera 1078.8 deg, logged spin not accepted by the tool |
| Gyro noise at rest | SD 0.058 deg/s (n 199) | robot still on the floor |
| IMU mount roll / pitch | -6.03 / 1.09 deg | accelerometer at rest |
| Track width (deployed) | 268.7 mm | 277.1 mm from the accepted spin checks at 69.85 mm wheels, x 67.725/69.85 (mean calibrated diameter); deployed |
| Encoder counts/rev (nominal, not measured) | 560.0 | robot.toml value in use for the maze runs |
| Turn lead (deployed) | 140.0 ms | robot.toml value in use for the maze runs |
| Turn tolerance (deployed) | 0.5 deg | robot.toml value in use for the maze runs |
| Gyro scale (deployed) | 0.98375 | mean of the four accepted spin checks (0.9834-0.9841); deployed |
