# SPADE: My narrow-space exploration tests

**Shez007 | Robotics project | December 2026**

## Why I tested this

One of the biggest challenges I had with SPADE was getting it to explore a narrow indoor area autonomously without getting stuck or constantly turning around. My robot uses a Raspberry Pi, an STM32 motor controller and an LD06 LiDAR. For navigation, I use ROS 2, SLAM Toolbox and Nav2.

I ran roughly 25 physical exploration trials in a confined area. My approach was to run the robot, watch its decisions and then adjust parameters before repeating the test. When the robot struggled, I looked at whether it was choosing the wrong frontier, failing to make progress or getting stuck in a recovery loop.

The main problems I noticed were aggressive turning during recovery and difficulty dealing with obstacles that were not on the original map. I wanted the robot to explore thoroughly while being more conservative around objects. I did not keep a complete numerical record for every physical trial, so the table below is based on the parameter settings in my saved source versions.

## My parameter tuning

I went through several versions of the explorer. Initially, I focused on how long the robot should attempt a goal before giving up. I then looked at blacklist radius, path selection and the minimum clearance around a potential goal. Here are some of the changes I made during development with AI assistance.

| Version/file | Parameters | Why I changed the approach |
|---|---|---|
| `explorer_node_v23.py` | Progress window 10 s; required displacement 0.10 m; blacklist TTL 120 s; radius 0.25 m | Detect lack of progress and temporarily reject unproductive targets. |
| `frontier_explorer_v26_fast_finish.py` | Progress window 15 s; displacement 0.08 m; TTL 150 s; radius 0.45 m; cleanup timeout 22 s; no-candidate window 12 s | Allow more time for gradual motion, suppress repeated nearby failed goals, and bound the endgame. |
| `frontier_explorer_v27_complete_finish.py` | Cleanup timeout 32 s; no-candidate window 18 s; maximum endgame relaxations reduced from 2 to 1; cleanup mode recomputed from current map | Give late exploration more time without permanently relaxing the completion criteria. |
| `explorer_node_v31_1_area_complete.py` | Up to 8 path tests; progress timeout 15 s; normal/cleanup goal-distance thresholds 0.35/0.12 m; path clearance threshold 0.105 m | Evaluate routes and distinguish ordinary exploration from cleanup. Older experimental recovery settings are not current deployment recommendations. |
| `frontier_explorer_rviz_optimized.py` | Up to 2 path tests; planning period 1.5 s; 0.90 m minimum handoff jump; 3 cycles before backtracking unlock | Reduce planning churn and avoid immediately reversing direction while a branch has options. |
| `explorer_node_spaced.py` | Goal cost limit 75; minimum/tiny clearance 0.05/0.025 m; stall timeout 8 s; reversal penalty 8 | Earlier scoring and reachability configuration. |
| [`frontier_explorer.py`](../research/frontier_explorer.py) | Goal cost limit 60; minimum/tiny clearance 0.32/0.26 m; stall timeout 6 s; reversal penalty 20 | Prefer roomier goals, abandon blocked candidates sooner, and discourage oscillation. This is retained research code with experimental recovery, not certified hardware control. |
| [`indoor_nav.yaml`](../robot/indoor_nav.yaml) | Proposed scan marking and clearing; static/obstacle/inflation layers; wait-only behavior tree; velocity limits and collision-monitor parameters | Isolate live obstacles from the persistent map and remove aggressive spin recovery from the proposed profile. Hardware validation remains outstanding. |

The versions are not in exact trial order, because some were separate experiments. I also learned that frontier clearance and costmap inflation are different things. Reducing one number does not necessarily mean the robot can fit through a gap.

## My software test setup

To demonstrate the narrow-space problem in a way that someone else can reproduce, I worked with ChatGPT/Codex to create 25 additional automated tests for my [frontier selection function](../robot/studio_navigation.py). These are software tests, separate from the physical runs.

I used a synthetic occupancy grid with two parallel walls and a frontier at the end of the known free space. I varied two parameters:

- Corridor width: 0.45, 0.65, 0.85, 1.05 and 1.25 m.
- Clearance input: 0.10, 0.15, 0.20, 0.25 and 0.30 m.
- Grid resolution: 0.05 m per cell.

This gives 5 × 5 = 25 combinations. I kept the robot position relative to the corridor and the map geometry consistent, varying only those two inputs. The criterion was whether the function selected the expected number of reachable frontier goals. A selected goal also had to be on the free side of the frontier, in the correct map frame and within the inflated corridor.

### How I worked out the expected result

The frontier selection algorithm expands occupied cells before searching for a reachable frontier. For this test setup, I can calculate how many free cells are left after inflation.

Let W = corridor width, r = map resolution and c = clearance input.

```text
N = W / r                    original free cells across the corridor
n = ceil(1.42 × c / r)       inflated cells per wall
N_remaining = max(0, N - 2n)
```

In this setup, the frontier needs at least four connected free cells. If fewer than four cells remain, I expect the function to return no goal.

**Example – C13**

For a corridor width of 0.85 m and clearance input of 0.20 m:

1. N = 0.85 / 0.05 = 17 cells.
2. n = ceil(1.42 × 0.20 / 0.05) = 6 cells.
3. N_remaining = 17 - (2 × 6) = 5 cells.
4. Since 5 ≥ 4, I expect one frontier goal.

The actual output was one candidate at (2.225 m, 0.525 m), so the test passed.

**Example – C14**

If I increase the clearance to 0.25 m without changing the corridor width, n increases to 8 cells. Only 17 - (2 × 8) = 1 cell remains. I expect zero frontier goals, and that is what the test returned.

This explains why finding the right clearance value made such a difference when testing my robot in a tight area.

## Test results

| ID | Corridor (m) | Clearance input (m) | Inflation (cells/side) | Remaining free cells | Expected goals | Observed goals | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| C01 | 0.45 | 0.10 | 3 | 3 | 0 | 0 | PASS |
| C02 | 0.45 | 0.15 | 5 | 0 | 0 | 0 | PASS |
| C03 | 0.45 | 0.20 | 6 | 0 | 0 | 0 | PASS |
| C04 | 0.45 | 0.25 | 8 | 0 | 0 | 0 | PASS |
| C05 | 0.45 | 0.30 | 9 | 0 | 0 | 0 | PASS |
| C06 | 0.65 | 0.10 | 3 | 7 | 1 | 1 | PASS |
| C07 | 0.65 | 0.15 | 5 | 3 | 0 | 0 | PASS |
| C08 | 0.65 | 0.20 | 6 | 1 | 0 | 0 | PASS |
| C09 | 0.65 | 0.25 | 8 | 0 | 0 | 0 | PASS |
| C10 | 0.65 | 0.30 | 9 | 0 | 0 | 0 | PASS |
| C11 | 0.85 | 0.10 | 3 | 11 | 1 | 1 | PASS |
| C12 | 0.85 | 0.15 | 5 | 7 | 1 | 1 | PASS |
| C13 | 0.85 | 0.20 | 6 | 5 | 1 | 1 | PASS |
| C14 | 0.85 | 0.25 | 8 | 1 | 0 | 0 | PASS |
| C15 | 0.85 | 0.30 | 9 | 0 | 0 | 0 | PASS |
| C16 | 1.05 | 0.10 | 3 | 15 | 1 | 1 | PASS |
| C17 | 1.05 | 0.15 | 5 | 11 | 1 | 1 | PASS |
| C18 | 1.05 | 0.20 | 6 | 9 | 1 | 1 | PASS |
| C19 | 1.05 | 0.25 | 8 | 5 | 1 | 1 | PASS |
| C20 | 1.05 | 0.30 | 9 | 3 | 0 | 0 | PASS |
| C21 | 1.25 | 0.10 | 3 | 19 | 1 | 1 | PASS |
| C22 | 1.25 | 0.15 | 5 | 15 | 1 | 1 | PASS |
| C23 | 1.25 | 0.20 | 6 | 13 | 1 | 1 | PASS |
| C24 | 1.25 | 0.25 | 8 | 9 | 1 | 1 | PASS |
| C25 | 1.25 | 0.30 | 9 | 7 | 1 | 1 | PASS |

**25/25 software cases passed.** The function accepted 13 frontiers and correctly rejected 12. When I included the 30 existing tests, the full offline test suite passed 55/55.

## What I learned

The results show the trade-off I was dealing with during physical testing. If the clearance is too restrictive, an open corridor can be rejected before the robot even attempts to navigate it. If it is too permissive, the frontier selector may choose a goal that is inappropriate for the actual robot footprint.

For example, the 0.85 m synthetic corridor produced a goal at clearance inputs of 0.10, 0.15 and 0.20 m. At 0.25 and 0.30 m, it rejected the frontier. The 1.25 m corridor accepted all five settings, whereas the 0.45 m corridor rejected all five because too few free frontier cells remained.

My next step is to validate the revised indoor Nav2 profile on the physical robot, particularly its recovery behavior, live obstacle marking and the clearance around the chassis. The software sweep verifies frontier selection, not physical collision safety. For future runs, I want to record measured corridor width, parameter values, completion time, recovery events, minimum clearance and stop reason so that I can compare results quantitatively.

## Running the tests

```bash
python -m pip install -r requirements.txt
cd robot
python -m unittest discover -v
python test_corridor_sweep.py --csv
```

- [Test script](../robot/test_corridor_sweep.py)
- [Full results CSV](corridor-sweep-results.csv)
- [Frontier selection code](../robot/studio_navigation.py)
- [Exploration research code](../research/frontier_explorer.py)
- [Current proposed indoor Nav2 settings](../robot/indoor_nav.yaml)

## How I used AI

SPADE is my personal robotics project. I assembled and tested the hardware and made the project decisions. I used several AI tools throughout development to help implement ideas, troubleshoot problems and review the software.

| Tool | How I used it |
|---|---|
| ChatGPT / Codex (OpenAI) | Navigation and telemetry development, code review, the 25-case software test sweep and assistance with writing up my results. |
| Claude Code (Anthropic) | Core app development, code integration, testing and coordination across the project. |
| Gemini (Google) | Independent technical recommendations and reviews, including LiDAR obstacle handling and camera/follow functionality. |
| Antigravity (Google) | UI/UX mockups, map presentation and app interface development. |

I use these tools as development assistants. The physical experimentation, hardware and project direction are mine; the additional automated test results can be reproduced using the source code in this repository.
