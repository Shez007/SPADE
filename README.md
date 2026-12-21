# SPADE
**Autonomous indoor robot exploration and navigation**

SPADE is my independent robotics project. I built a differential-drive rover using a Raspberry Pi, an STM32 motor controller and an LD06 2D LiDAR, and use ROS 2, SLAM Toolbox and Nav2 for navigation. This repository focuses on my robot exploration and navigation work.

[Project webpage](https://shez007.github.io/SPADE/) · [Exploration research](research/frontier_explorer.py) · [Frontier goal selection](robot/studio_navigation.py) · [Exploration test report (25 cases)](docs/EXPLORATION_TESTING.md)

## Engineering focus

| Capability | Implementation |
| --- | --- |
| Frontier exploration | Reachability flood fill on an occupancy grid, obstacle inflation, clustering of free/unknown boundaries and distance-weighted ranking. |
| Exploration research | Nav2-based exploration with candidate scoring, route continuity, progress monitoring, failed-frontier cooldown and end-of-exploration heuristics. |
| Point-to-point navigation | Cost-aware grid planning, diagonal collision checks, FollowPath execution, route publication and bounded replanning. |
| Dynamic obstacles | Nav2 static + live laser obstacle + inflation layers; marking and raytraced clearing keep live obstacles separate from the master map. |
| Safety | Scan freshness, collision-monitor publisher checks, stop/cancel ordering, and a wait-only recovery tree in the proposed indoor profile. |
| Telemetry and camera | Report current pose, frontiers, planned route, obstacle proximity, command acknowledgements and authenticated camera availability. |

## Architecture

```mermaid
flowchart TD
    L[LD06 LiDAR] --> S[SLAM Toolbox]
    L --> C[Nav2 live costmaps]
    S --> C
    C --> F[Frontier selection / path planning]
    F --> N[Nav2 controller]
    N --> M[Velocity smoothing and collision monitor]
    M --> B[STM32 drivetrain]
    F --> E[SPADE edge telemetry]
    B --> E
```

## Source layout

- [robot/studio_navigation.py](robot/studio_navigation.py): dependency-free frontier candidate selection.
- [research/frontier_explorer.py](research/frontier_explorer.py): earlier autonomous ROS 2 exploration experiment, including navigation feedback and recovery.
- [robot/spade_go.py](robot/spade_go.py): waypoint planning, path following, live path validation, spin watchdog and saved Home.
- [robot/spade_body.py](robot/spade_body.py): app-to-ROS motion supervision and stop handling.
- [robot/spade_edge.py](robot/spade_edge.py): ROS telemetry and command bridge.
- [robot/indoor_nav.yaml](robot/indoor_nav.yaml): proposed conservative indoor Nav2 parameter overlay; paired with two wait-only behavior trees.
- [robot/camera_bridge.py](robot/camera_bridge.py): opt-in authenticated camera status and frames.
- [robot/test_*.py](robot/): offline unit and contract tests, exercising real code with ROS interfaces stubbed.

## Testing evidence

I tested the robot in a narrow area roughly 25 times, adjusting parameters between runs. In my [exploration testing report](docs/EXPLORATION_TESTING.md), I explain my parameter changes and include a separate reproducible 25-case software experiment that I developed with ChatGPT/Codex. **All 25 cases passed**, and the complete offline suite passed **55/55**. I also explain how I worked with ChatGPT, Claude Code, Gemini and Antigravity.

## Reproduce the software tests

Python 3.10+ and NumPy are sufficient for the offline suite. From this repository:

```bash
python -m pip install numpy
cd robot
python -m unittest discover -v
```

The webpage uses a small synthetic occupancy grid from a reproducible frontier test. It does not operate the robot or display live household data.

## Hardware integration status

The research explorer is retained as engineering history; it has experimental direct velocity recovery and should **not** be deployed unchanged. The indoor overlay is a proposed configuration, not a complete Nav2 launch package; adapt its absolute behavior-tree paths, footprint, frames and topics for the installed robot. The full ROS hardware stack, vendor motor drivers, private app and map are not included. The updated indoor profile has not yet passed physical navigation validation. No claim is made that offline tests certify collision safety.
