# Turtlesim Catch Turtle — ROS 2 Assignment

A ROS 2 Python package implementing an autonomous "catch and follow" simulation using the Turtlesim environment. A master turtle hunts down randomly spawned turtles and assembles them into a trail-following chain formation.

---

## Overview

This project is divided into three sub-tasks:

| Sub-task | Points | Description |
|----------|--------|-------------|
| A | 20 | Randomly spawn a new turtle every 3 seconds |
| B | 50 | Master turtle autonomously chases and catches the nearest turtle |
| C | 30 | Caught turtles form a chain and follow the master along its exact trail |

---

## Features

- **Autonomous pursuit** — Master turtle (`turtle1`) continuously targets the nearest uncaptured turtle using smooth proportional control with a cosine-squared speed profile to avoid circling behaviour.
- **Trail-based chain following** — Captured turtles follow the master's recorded path using arc-distance interpolation, keeping each member precisely on the master's trajectory rather than cutting corners.
- **Dynamic speed scaling** — The master turtle's maximum speed decreases with each new capture, keeping the tail of a long chain from snapping loose.
- **Two-state join sequence** — Newly captured turtles enter a `JOINING` state (brisk approach to their chain slot) before transitioning to `FOLLOWING` (steady trail tracking), avoiding chaotic jumps into formation.
- **Serpentine patrol** — When no targets are present, the master performs a serpentine sweep across the canvas to ensure even coverage.
- **Soft boundary avoidance** — A quadratic push field steers the master away from the canvas walls before they are reached, using a two-tier system (soft zone + hard emergency zone).
- **Visual clarity** — The master turtle's trail is rendered as a thick golden-yellow line (`RGB 255, 220, 0`, width 4 px) so the chain path stands out against the blue background. All follower turtles have their pens disabled to keep the canvas clean.
- **Non-blocking pen control** — Pen service calls are queued and dispatched only when the service is ready, preventing the ROS 2 event loop from stalling.

---

## Package Structure

```
turtle_catch_ws/
└── src/
    └── turtle_bringup/
        ├── turtle_bringup/
        │   ├── turtle_spawner.py      # Sub-task A: random turtle spawner
        │   └── turtle_controller.py   # Sub-tasks B & C: pursuit + chain following
        ├── setup.py
        └── package.xml
```

---

## Requirements

- ROS 2 Humble (Ubuntu 22.04 / WSL2)
- `turtlesim` package  
- Python 3.10+

---

## Build & Run

**1. Build the package**

```bash
cd ~/turtle_catch_ws
colcon build --packages-select turtle_bringup
source install/setup.bash
```

**2. Set the environment variable** (required in every terminal)

```bash
export ROS_LOCALHOST_ONLY=1
```

**3. Launch — open three separate terminals, each with the export above**

```bash
# Terminal 1 — Turtlesim window
ros2 run turtlesim turtlesim_node

# Terminal 2 — Turtle spawner
ros2 run turtle_bringup turtle_spawner

# Terminal 3 — Turtle controller
ros2 run turtle_bringup turtle_controller
```

---

## Key Parameters

All parameters are defined at the top of each file and can be tuned without modifying any logic.

### `turtle_controller.py`

| Parameter | Default | Description |
|-----------|---------|-------------|
| `FOLLOW_DIST` | `2.0` | Arc-distance between each chain member |
| `CATCH_DIST` | `0.5` | Capture threshold (units) |
| `MASTER_MAX_LINEAR` | `2.5` | Master turtle maximum speed |
| `MASTER_MIN_LINEAR` | `0.9` | Speed floor when chain is long |
| `MASTER_SPEED_PER_FOLLOWER` | `0.18` | Speed reduction per captured turtle |
| `MASTER_ANGULAR_K` | `0.8` | Angular gain (lower = wider, smoother arcs) |
| `TRAIL_RECORD_STEP` | `0.1` | Trail sampling resolution (units) |
| `BOUNDARY_MIN / MAX` | `1.8 / 9.2` | Safe movement boundary on each axis |
| `MASTER_PEN_R/G/B` | `255, 220, 0` | Master trail colour (golden yellow) |
| `MASTER_PEN_WIDTH` | `4` | Master trail line width (pixels) |

### `turtle_spawner.py`

| Parameter | Default | Description |
|-----------|---------|-------------|
| `SPAWN_X/Y_MIN` | `2.0` | Minimum spawn coordinate |
| `SPAWN_X/Y_MAX` | `9.0` | Maximum spawn coordinate |
| Spawn interval | `3.0 s` | New turtle every 3 seconds (set in `create_timer`) |

---

## How It Works

### Master turtle pursuit
The master computes the angle error to the nearest target and applies a proportional angular command (gain `0.8`). Forward speed is scaled by `cos²(angle_error)`, so the turtle always maintains a minimum speed and approaches in smooth arcs rather than tight spirals. A boundary correction field is added on top to curve the path away from walls.

### Trail recording
Every time the master moves at least `TRAIL_RECORD_STEP` units, the current pose `(x, y, θ)` is appended to a bounded deque. This gives a dense, accurate record of the path at uniform arc-distance intervals.

### Chain following
Each follower at chain index `i` targets the point exactly `i × FOLLOW_DIST` arc-units behind the trail head, found by walking backwards through the trail deque and linearly interpolating within each segment. If the trail is not yet long enough for a follower's slot, the follower holds position rather than snapping to the wrong location.

### Dynamic speed
```
max_speed = max(MASTER_MIN_LINEAR,
                MASTER_MAX_LINEAR − num_followers × MASTER_SPEED_PER_FOLLOWER)
```
With 7 followers this gives ≈ 1.24 units/s, slow enough for the tail to remain tightly coupled.

---

## Canvas Notes

The Turtlesim canvas is fixed at **11.088 × 11.088 units** and cannot be resized. Spawn and patrol ranges are kept within `2.0 – 9.0` on both axes to leave a comfortable margin from the walls.

---

## Author

Dicong Li — University of Aberdeen,  South China Normal University, JC3506 Software Design and Implementation
Ruyi Gong — University of Aberdeen, South China Normal University, JC3506 Software Design and Implementation
