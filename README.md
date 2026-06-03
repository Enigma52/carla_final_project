# CARLA Autonomous Driving Final Project

## Project Overview

This project implements a modular autonomous driving system in the CARLA Simulator.

The ego vehicle follows a generated route using classical control methods, reacts to obstacles and traffic lights, and records driving metrics for evaluation. The project is based on topics from the course *Software Development for Intelligent Autonomous Vehicles*, including modular self-driving pipelines, vehicle control, lane following, direct-perception-style affordances, traffic-light handling, and scenario-based evaluation.

The system is intentionally built as an explainable modular pipeline instead of a black-box neural network.

---

## Main Features

- Ego vehicle spawning in CARLA
- Route generation using CARLA waypoints
- Lane following using a Stanley controller
- Speed control using a PID controller
- Speed reduction before sharp turns
- Turn-aware Stanley controller for left turns
- Static obstacle detection and safe braking
- Traffic light detection and stopping
- Forced red-light mode for deterministic tests
- Background traffic vehicles using CARLA Traffic Manager
- Scenario presets for repeatable experiments
- Driving metrics summary
- CSV experiment logging

---

## System Architecture

```text
CARLA World
   │
   ├── Route Planner
   │     └── Generates waypoints from the start point
   │
   ├── Perception
   │     ├── Obstacle detection
   │     ├── Traffic light detection
   │     └── Background traffic helpers
   │
   ├── Planning
   │     └── Turn speed planning
   │
   ├── Control
   │     ├── PID speed controller
   │     └── Stanley steering controller
   │
   ├── Sensors
   │     ├── Collision sensor
   │     └── Optional lane invasion sensor
   │
   └── Evaluation
         ├── Driving metrics
         └── CSV logger
```

---

## Project Structure

```text
carla_final_project/
│
├── main.py
│
├── controllers/
│   ├── __init__.py
│   ├── pid_controller.py
│   └── stanley_controller.py
│
├── perception/
│   ├── __init__.py
│   ├── background_traffic_spawner.py
│   ├── obstacle_detector.py
│   ├── traffic_light_handler.py
│   └── traffic_spawner.py
│
├── planning/
│   ├── __init__.py
│   └── turn_speed_planner.py
│
├── sensors/
│   ├── __init__.py
│   ├── collision_sensor.py
│   └── lane_invasion_sensor.py
│
├── evaluation/
│   ├── __init__.py
│   ├── csv_logger.py
│   └── driving_metrics.py
│
└── results/
    └── experiments_summary.csv
```

The `results/` folder is created automatically after running an experiment.

---

## Requirements

### Software

- CARLA Simulator
- Python version compatible with the installed CARLA Python API
- CARLA Python package available in the Python environment

### Recommended Setup

1. Start the CARLA simulator.
2. Open a terminal in the project folder.
3. Run one of the scenario commands below.

Example:

```bash
python main.py --scenario lane_following
```

---

## Useful Spawn Points

The following spawn points were tested in `Town03`:

```text
0  - Starts before a roundabout, right lane
1  - Straight road that reaches a T-intersection
10 - Starts before a traffic-light intersection; later junction used for left turn
```

---

## Scenario Presets

The project includes predefined scenarios using the `--scenario` argument.

To list all available scenarios:

```bash
python main.py --list-scenarios
```

---

### 1. Lane Following

Basic lane following using PID and Stanley controllers.

```bash
python main.py --scenario lane_following
```

Purpose:

- Test basic route following
- Test Stanley steering
- Test PID speed control
- No forced obstacle or red-light behavior

---

### 2. Roundabout

Starts before a roundabout in the right lane.

```bash
python main.py --scenario roundabout
```

Purpose:

- Test route following near a roundabout
- Evaluate lane deviation in a curved road environment

---

### 3. Static Obstacle

Spawns a static vehicle ahead of the ego vehicle.

```bash
python main.py --scenario static_obstacle
```

Purpose:

- Test obstacle detection
- Test safe braking
- Verify that the ego vehicle stops before collision

---

### 4. Red Light

Forces traffic lights to red and tests stopping behavior.

```bash
python main.py --scenario red_light
```

Purpose:

- Test traffic-light detection
- Test red-light stopping
- Test creep behavior toward the stop area
- Test green confirmation logic

---

### 5. Combined Safety

Combines obstacle detection and red-light handling.

```bash
python main.py --scenario combined_safety
```

Purpose:

- Test multiple safety constraints together
- The ego vehicle should react to the most restrictive condition

---

### 6. Left Turn

Tests a left turn at an intersection using turn-aware control.

```bash
python main.py --scenario left_turn
```

Purpose:

- Test route branch selection
- Test left turn behavior
- Test turn speed planning
- Test turn-aware Stanley control
- Traffic-light handling is enabled by default

---

### 7. Conservative Left Turn

Uses more conservative parameters for the left turn.

```bash
python main.py --scenario left_turn_conservative
```

Purpose:

- Reduce lane deviation during turns
- Use slower turn speed
- Use stronger Stanley correction
- Use shorter lookahead during sharp turns

---

### 8. Left Turn with Forced Red Light

Tests left turn behavior with red-light handling forced.

```bash
python main.py --scenario left_turn_red_light
```

Purpose:

- Test traffic-light handling before or during a left-turn route
- Verify red-light stopping in a deterministic way

---

### 9. Background Traffic

Spawns additional vehicles controlled by CARLA Traffic Manager.

```bash
python main.py --scenario traffic
```

Purpose:

- Test the ego vehicle in a more realistic environment
- Background vehicles are controlled by CARLA
- Ego vehicle is still controlled by this project

---

### 10. Background Traffic + Red Light

Combines background traffic with red-light handling.

```bash
python main.py --scenario traffic_red_light
```

Purpose:

- Test a more realistic urban scenario
- Background vehicles are active
- Traffic lights are enabled
- Red lights are forced for deterministic testing

---

## Manual Mode

You can still run the system manually by using:

```bash
python main.py --scenario manual
```

Example:

```bash
python main.py --scenario manual --town Town03 --spawn-index 10 --target-speed 20
```

Manual left-turn example:

```bash
python main.py --scenario manual --town Town03 --spawn-index 10 --target-speed 20 --duration 90 --route-length 250 --junction-command left --enable-traffic-lights --scenario-name manual_left_turn
```

Manual background traffic example:

```bash
python main.py --scenario manual --town Town03 --spawn-index 1 --target-speed 20 --enable-obstacle-detection --spawn-background-traffic --background-vehicles 20 --scenario-name manual_traffic_20
```

---

## Important Command-Line Arguments

### Basic

```text
--town
--spawn-index
--target-speed
--duration
--route-length
--route-step
```

### Scenario Control

```text
--scenario
--scenario-name
--list-scenarios
```

### Route / Junction Control

```text
--junction-command straight|left|right
--max-junction-decisions
--branch-preview-distance
--route-debug
--dry-run-route
```

### Obstacle Detection

```text
--enable-obstacle-detection
--spawn-test-obstacle
--obstacle-index
--slow-distance
--stop-distance
```

### Traffic Lights

```text
--enable-traffic-lights
--force-red-lights
--traffic-light-slow-distance
--traffic-light-stop-distance
--traffic-light-detection-distance
--traffic-light-angle
--traffic-light-creep-speed
--green-confirm-time
```

### Background Traffic

```text
--spawn-background-traffic
--background-vehicles
--background-min-distance
```

### Turn Speed Planning

```text
--disable-turn-speed-control
--turn-lookahead-waypoints
--medium-turn-angle
--sharp-turn-angle
--medium-turn-speed
--sharp-turn-speed
```

### Turn-Aware Stanley

```text
--disable-turn-aware-stanley
--turn-lookahead
--medium-turn-lookahead
--turn-stanley-k
--medium-turn-stanley-k
--turn-stanley-smoothing
```

### Logging

```text
--log-interval
--results-dir
--no-csv-log
```

---

## Metrics

At the end of each run, the system prints a driving metrics summary.

Example metrics:

```text
Average speed
Max speed
Average absolute CTE
Max absolute CTE
Collisions
Lane invasions
Route progress
Experiment result
```

`CTE` means cross-track error, which is the lateral deviation from the route or lane center.

---

## CSV Logging

Each experiment is saved to:

```text
results/experiments_summary.csv
```

The CSV includes:

```text
timestamp
scenario
scenario_preset
town
spawn_index
target_speed_kmh
duration_sec
route_length_m
junction_command
obstacle_detection_enabled
traffic_lights_enabled
force_red_lights
background_traffic_enabled
background_vehicles
avg_speed_kmh
max_speed_kmh
avg_abs_cte_m
max_abs_cte_m
collisions
lane_invasions
route_progress_percent
result
```

Possible result values:

```text
PASS
FAIL_COLLISION
FAIL_LANE_DEVIATION
FAIL_NO_DATA
PARTIAL_LOW_PROGRESS
```

---

## Recommended Evaluation Plan

Run the following scenarios and compare the CSV results:

```bash
python main.py --scenario lane_following
python main.py --scenario static_obstacle
python main.py --scenario red_light
python main.py --scenario combined_safety
python main.py --scenario left_turn
python main.py --scenario left_turn_conservative
python main.py --scenario traffic
python main.py --scenario traffic_red_light
```

Then open:

```text
results/experiments_summary.csv
```

and compare:

- Collisions
- Lane deviation
- Route progress
- PASS/FAIL result
- Behavior differences between controlled and dynamic scenarios

---

## Debugging Tips

### Check Available Scenarios

```bash
python main.py --list-scenarios
```

### Draw Route Without Driving

```bash
python main.py --scenario manual --town Town03 --spawn-index 10 --route-length 250 --junction-command left --route-debug --dry-run-route
```

### Reduce Console Spam

```bash
--log-interval 20
```

or:

```bash
--log-interval 50
```

### More Conservative Left Turn

```bash
python main.py --scenario left_turn_conservative
```

### More Conservative Red-Light Stop

```bash
python main.py --scenario red_light --green-confirm-time 2.0
```

### More Background Vehicles

```bash
python main.py --scenario traffic --background-vehicles 25
```

---

## Course Connection

This project demonstrates a modular autonomous driving approach:

### Modular Pipeline

The system is divided into perception, planning, control, and evaluation modules.

### Perception

The system detects:

- Vehicles / pedestrians in front of the ego vehicle
- Traffic lights
- Collision events
- Lane invasion events when supported by the CARLA version

### Planning

The system generates routes using CARLA waypoints and modifies target speed according to:

- Obstacles
- Traffic lights
- Upcoming turns

### Control

The system uses:

- PID controller for longitudinal speed control
- Stanley controller for lateral path tracking
- Adaptive Stanley parameters during turns

### Evaluation

The system records driving metrics and saves the results to CSV for comparison across scenarios.

---

## Limitations

- The route planner is waypoint-based and simplified.
- The obstacle detector uses geometric filtering, not computer vision.
- Traffic-light detection depends on CARLA actor data.
- Pedestrian scenarios are not included by default.
- Background vehicles are controlled by CARLA Traffic Manager, not by this system.
- The system is designed for educational simulation, not real-world driving.

---

## Future Improvements

Possible extensions:

- Pedestrian detection scenario
- Better junction planning
- Right-turn and roundabout-specific behavior
- Camera-based lane detection
- Semantic segmentation input
- More advanced path planner
- Model Predictive Control
- Live dashboard for metrics

---

## Short Project Description

This project implements a modular autonomous driving system in CARLA. The ego vehicle follows a generated route using PID and Stanley controllers, reacts to obstacles and traffic lights, adapts its speed before turns, and records driving metrics for scenario-based evaluation.
