# RoboCup Junior Rescue Simulation — Maze Controller (Webots / Python)

This repository contains my Webots controller for the **RoboCup Junior Rescue Simulation (Maze)**.  
The robot solves a grid-based maze **without markers/tags**, using **three cameras** with OpenCV (HSV color segmentation) to detect walls, and **encoders + gyro** to move cell-by-cell with reliable turns. Navigation decisions are made by a lightweight finite-state machine and a left-hand-rule priority stack.

## What this project does

- **Maze perception via HSV segmentation**  
  The code thresholds camera images (front + side cameras) to detect the maze wall color and infer whether **front/left/right** are open or blocked.

- **Cell-by-cell motion with odometry**  
  Wheel **encoders** track distance (`cell_enc`) so the robot “centers” on each grid cell before making the next decision. A **gyro** is used to time/validate 90°/180° rotations (`turn_90`, `turn_180`).

- **Deterministic maze policy (left-hand rule)**  
  At each cell the controller builds a direction stack based on sensed walls and pops the next choice, effectively preferring **left → forward → right → back** as fallbacks.

- **Simple, robust state machine**  
  States: `init → forward → turn → finish`.  
  Forward advances until the next cell center or obstacle; turn executes a precise rotation and updates heading; finish emits a completion signal.

## Code overview (`rescue_sim.py`)

- **Devices**: two wheel motors with encoders, three cameras (`camera1/2/3`), `gyro`, and an `emitter`.
- **Key parameters**:
  - `cell_enc`: encoder delta that equals one grid cell.
  - `turn_90`, `turn_180`: rotation targets for precise turns.
  - `speed_max`, `speed_turn_max`: linear/turn speed caps.
  - `color_wall`: HSV range for walls; `color_black` and other palettes are defined for masking.
- **Core functions**:
  - `positioning()`: detects when a full cell has been traversed; updates `(x,z)` grid coordinates and sets `center=True` at the cell center.
  - `wall_update()`: grabs frames from the three cameras, applies HSV masks, and updates `wall['front'|'left'|'right']`; builds a direction list (stack) with **left/forward/right/back** preference based on openings.
  - `move_forward()`: drives straight at `speed_max` until blocked or cell center reached.
  - `move_turn()`: chooses next heading from the direction stack and performs a 90°/180° rotation using `motor_p(...)` with gyro feedback.
  - `move_finish()`: stops, logs, and `emitter.send('E')`.

The control loop is straightforward:

```python
while robot.step(timeStep) != -1:
    positioning()
    wall_update()
    move()
