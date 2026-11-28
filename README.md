# Maze Solver Collection

This folder contains **four categories, eight unique sketches, and two archived duplicates (ten sketches total)** copied from the original project folders, plus one new merged sketch. Each copy has a description block at the top of the `.ino` file, and each lives in its own Arduino sketch folder so it can be opened and uploaded directly.

The original files were **not modified**. All descriptions were written into these copies only.

## Contents

| Folder / sketch | Source file | Category | Front object sensor | Returns to origin | Control style |
|---|---|---|---|---|---|
| `Simple_Maze_Solver` | `sketch_feb16a\sketch_feb16a.ino` | Simple | No | No | Delay-based left-hand rule |
| `Simple_Claude_PID_Maze_Solver` | `CLAUDE_MAZE\claude_pid.ino` | Simple (improved) | No | No | PD steering + soft start |
| `Simple_Claude_Smooth_Maze_Solver` | `CLAUDE_MAZE\claude_maze_smooth.cpp` | Simple (improved) | No | No | Proportional steering + pulsed turns |
| `Object_Sensor_Maze_Solver` | `Maze_solver\Maze_solver.ino` | Object sensor | Yes (HC-SR04) | Yes | Delay-based left-hand rule |
| `Object_Sensor_Replay_Only_Maze_Solver` | `The_finalllllllllllllllllllllllll_bosssssssssssssssssssssssss\...ino` | Object sensor (replay only) | Yes (HC-SR04) | No | Delay-based left-hand rule |
| `Return_To_Origin_Maze_Solver` | `Maze_solver_1\The_final_return_to_origin\The_final_return_to_origin.ino` | Return to origin | Yes (HC-SR04) | Yes | Delay-based left-hand rule |
| `Return_To_Origin_No_Sensor_Maze_Solver` | `CLAUDE_MAZE\Return_to_start\Return_to_start.ino` | Return to origin (improved) | No | Yes | Corrected delay-based left-hand rule |
| `PID_Maze_Solver` | New merged sketch (line-follower v1/v2 + maze logic) | PID (analog) | No | No | Analog PID + left-hand rule |

### Archived duplicates

| Folder / sketch | Source file | Duplicate of |
|---|---|---|
| `Duplicates\HOPE_Final_Maze_Duplicate` | `HOPE_final_maze\HOPE_final_maze.ino` | `Object_Sensor_Maze_Solver` |
| `Duplicates\Claude_Maze_Root_Duplicate` | `claude_maze.cpp` (root) | `Return_To_Origin_No_Sensor_Maze_Solver` |

## Category 1 - Simple maze solvers

These all record a path, shorten it, and replay it. None of them returns to the start.

### `Simple_Maze_Solver`
- The simplest and easiest to understand.
- Five **digital** IR sensors on A1-A5.
- Left-hand rule at junctions.
- Records `L`, `R`, `S`, `B` moves and shortens the path on the fly.
- Blinks, waits 10 seconds at the end, then replays the shortened path.
- Good starting point for learning the maze logic.

### `Simple_Claude_PID_Maze_Solver`
- Improved version of the simple solver.
- PD steering: five-sensor weighted error `-2/-1/0/+1/+2`, `Kp = 20`, `Kd = 10`.
- Soft-start ramp, smooth continuous turns, and sensor-gated junction advance instead of blind `delay(leapTime)` moves.
- Replay-only; no ultrasonic sensor and no return-to-start.
- More aggressive tuning than the smooth version, so tune `Kp`/`Kd` on the actual track.

### `Simple_Claude_Smooth_Maze_Solver`
- Second improved version, tuned for gentler motion.
- Proportional steering: slows the right wheel when the right-near sensor sees the line, and the left wheel when the left-near sensor sees it.
- Pulsed turns (`turnSpeed 80`) and a slower U-turn (`uTurnSpeed 70`).
- Replay-only; no ultrasonic sensor and no return-to-start.
- Uses `resetSpeed()` after each straight so the turn PWM is not left altered.

## Category 2 - Maze solver with front object sensor

### `Object_Sensor_Maze_Solver`
- Same line-maze logic as the simple version.
- Adds an **HC-SR04** ultrasonic sensor on trig 11 / echo 12.
- Checks for obstacles every 10th loop; if something is within 5 cm it performs a U-turn.
- Records and shortens the forward path.
- At the end it builds the return path by reversing the path and swapping `L` <-> `R`, then drives back to the start.
- This is the full original build: front object sensor **and** return-to-origin.

### `Object_Sensor_Replay_Only_Maze_Solver`
- Same object-sensor/ultrasonic logic, but **replay-only**.
- Records and shortens the forward path while exploring.
- At the end patch it blinks, waits 10 seconds, then replays the stored path from the start.
- Does **not** build a return path and does not drive back to the origin.
- Use this if you want obstacle detection but not the return trip.

## Category 3 - Maze solver with return to origin

### `Return_To_Origin_Maze_Solver`
- Same core algorithm, with the front object sensor and return-to-origin behavior.
- Line polarity is **inverted**: `base = 1`, `line = 0` (black line on a white surface).
- `enableA` / `enableB` are swapped compared with the object-sensor version.
- Blinks the LED 13 times at the end.
- Returns to the start and stops when all five sensors are off the line.

### `Return_To_Origin_No_Sensor_Maze_Solver`
- Same return-to-origin idea, but **without** the HC-SR04 front object sensor.
- Uses the corrected delay-based left-hand logic from the CLAUDE_MAZE folder.
- Records and shortens the forward path, then reverses it and swaps `L` <-> `R` for the return trip.
- U-turns at the end point and follows the return path back to the start.
- Stops when the line ends (all sensors off) and then blinks the LED.
- Includes the fixes for path bounds, the spurious `D` writes in `shortPath()`, the `printPath()` over-read and recursive `endMotion()`.

## Category 4 - PID maze solver (5-channel analog array)

### `PID_Maze_Solver`
- **New sketch added to this collection** (not copied from an older folder). It merges the analog line-follower code with the maze logic:
  - running/steering from the line-follower: analog sensors, per-sensor calibration stored in EEPROM, weighted position, PID at 200 Hz;
  - maze behaviour from the solvers: left-hand rule, `L`/`R`/`S`/`B` path recording, the same 7-rule path shortening, finish-patch detection, 10-second wait and replay.
- Five **analog** IR sensors on A0-A4 (A0 = leftmost), calibrated to 0-1000.
- Fixes the line-follower v1/v2 position divisor bug (the error used to come out 8x too large).
- Calibration and run buttons, with LED feedback for calibration start, save and failure.
- **Different pin map** from the sketches above - see the hardware map below.

## Duplicates (archive)

These are exact/same-code copies kept only for completeness. Use the main sketches above for normal work.

### `Duplicates\HOPE_Final_Maze_Duplicate`
- Exact duplicate of `Maze_solver\Maze_solver.ino`, already included as `Object_Sensor_Maze_Solver`.
- Same hardware and behavior: HC-SR04 obstacle check plus return-to-origin.

### `Duplicates\Claude_Maze_Root_Duplicate`
- Same code as `CLAUDE_MAZE\Return_to_start\Return_to_start.ino`, already included as `Return_To_Origin_No_Sensor_Maze_Solver`; only line endings differ.
- Original was a `.cpp`; the copy was renamed to `.ino` so the Arduino IDE can open it.
- No HC-SR04 object sensor; returns to the origin.

## Shared hardware map

These are the pins used by the copied maze sketches (Categories 1-3 and the duplicates).

| Function | Pins |
|---|---|
| Line sensors | leftFar A1, leftNear A2, center A3, rightNear A4, rightFar A5 |
| Left motor | leftMotor1 3, leftMotor2 4 |
| Right motor | rightMotor1 6, rightMotor2 7 |
| Motor enable/PWM | enableA 9, enableB 10 (swapped in `Return_To_Origin_Maze_Solver` and `Object_Sensor_Maze_Solver`) |
| HC-SR04 (object-sensor and with-sensor return variants) | trig 11, echo 12 |
| Status LED | 13 |

### `PID_Maze_Solver` pin map (different)

| Function | Pins |
|---|---|
| Line sensors (analog) | A0..A4, A0 = leftmost |
| Left motor | AIN1 3, AIN2 4, PWMA 10 |
| Right motor | BIN1 6, BIN2 7, PWMB 9 |
| TB6612 STBY | tied to VCC on the module (not driven by code) |
| START button (active LOW) | 12 |
| CALIBRATION button (active LOW) | 11 |
| Status LED | 13 |

## How to use

1. Open the desired subfolder in the Arduino IDE; the `.ino` name matches the folder name.
2. Select the correct board and port.
3. Check the line-sensor polarity (`base` / `line`) before running.
4. Place the robot on the line and power it up.
5. Tune `leapTime`, `botspeed`, `blockDistance`, `Kp`/`Kd` (where present) on the actual track.

The older sketches use fixed `delay()` moves, so behavior changes with battery voltage, surface grip and sensor height.

## Notes

- `PID_Maze_Solver` is a **new** sketch written for this collection. It does not replace any original sketch and uses its own pin map and EEPROM calibration layout.
- The `claude_maze_smooth.cpp` and root `claude_maze.cpp` copies were renamed to `.ino` so the Arduino IDE treats them as sketches. The original `.cpp` files are untouched.
- `HOPE_final_maze\HOPE_final_maze.ino` is an exact duplicate of the object-sensor file and is archived under `Duplicates`.
- The root `claude_maze.cpp` is the same code as the no-sensor return variant and is archived under `Duplicates`.
- The older sketches use fixed-size `path[50]` buffers and do not bounds-check every write. Very long mazes can overflow them.
