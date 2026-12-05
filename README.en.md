# Quadruped-SAR

[简体中文](README.md)

**First release · v1.0.0**

Quadruped-SAR is a Webots simulation project for autonomous search and rescue with heterogeneous robots. It began as a project for the *Intelligent Robotics Technology Practice I* course taken by the 2023 cohort of Robotics Engineering students at Shandong University. It explores how quadrupeds can perceive, move, and work with other robots in complex disaster environments.

The team consists of two quadrupeds and one wheeled robot. Each builds a map, plans paths, and searches for targets in an unknown environment, using radio to share observations and coordinate tasks. Assignments account for the different mobility of the two platforms. The wheeled robot moves efficiently on level ground, while the quadrupeds can reach areas with low clearances, steps, and rubble.

The system also includes reinforcement-learning policies for specialized locomotion, autonomous recovery after falls, live map and status views, and natural-language task command powered by a large language model.

The repository provides simulation scenarios from single-robot motion control to integrated multi-robot rescue, along with tools for training, deployment, testing, and performance evaluation.

## Contents

- [Demonstrations](#demonstrations)
- [Main features](#main-features)
- [System architecture](#system-architecture)
- [Core methods](#core-methods)
- [Experiments and performance](#experiments-and-performance)
- [Environment and installation](#environment-and-installation)
- [Quick start and usage](#quick-start-and-usage)
- [Repository layout](#repository-layout)
- [Reinforcement learning and policy development](#reinforcement-learning-and-policy-development)
- [Limitations and future work](#limitations-and-future-work)
- [Sources and licenses](#sources-and-licenses)
- [Closing remarks](#closing-remarks)

## Demonstrations

*Search and rescue at the research station*

![Research station overview](docs/images/research-station-overview.jpg)

*Search and rescue at the earthquake-damaged research station*

![Earthquake-damaged research station overview](docs/images/earthquake-station-overview.jpg)

[Download the integrated search-and-rescue demonstration (MP4)](https://github.com/flying-fish8/Quadruped-SAR/releases/download/v1.0.0/Quadruped-SAR.mp4) (available once v1.0.0 is published).

## Main features

### 1. Robot motion control

The quadrupeds use a reinforcement-learning gait policy for forward and backward motion, lateral steps, and turning. They also support body-height adjustment, lying down, standing up, and lifting a leg. The wheeled robot uses differential drive for planar motion and turning.

The project supports keyboard and autonomous control. A dedicated motion fixture lets you test the robots' basic mobility.

### 2. Online mapping, path planning, and obstacle avoidance

Each robot combines onboard lidar readings with its pose to update an occupancy grid and plan paths from the evolving map.

The system uses A* for global planning and combines it with local obstacle avoidance, terrain checks, and dynamic replanning. Robots can detour around obstacles and autonomously reach specified goals in an unknown environment. When a route is blocked, they can replan and adapt their motion to the conditions ahead.

### 3. Autonomous exploration and rescue

Robots use frontier-based exploration to search unknown areas without a complete map. An RGB camera detects and localizes search targets.

The system plans search tasks from observed coverage, candidate target positions, and path cost. A robot that spots a possible target approaches it for visual verification, then resumes searching once it confirms the target.

### 4. Heterogeneous multi-robot coordination

The system supports two-quadruped teams and mixed teams of quadrupeds and wheeled robots. Each robot senses, plans, and makes decisions independently. Radio messages carry map observations, search progress, target clues, and task status.

Task allocation considers path cost, travel speed, and terrain capability so that the team can take advantage of each platform's strengths and reduce repeated searches and unnecessary travel.

The robots also coordinate passing and narrow-corridor access, apply safety measures during communication outages, and hand off unfinished tasks.

### 5. Difficult-terrain traversal and reinforcement learning

The project develops specialized quadruped skills for disaster terrain such as low passages, steps, and rubble.

The policies for low-clearance walking and active stepping are trained with PPO in MuJoCo, exported to ONNX, and deployed in Webots. This is a simulator-to-simulator (Sim2Sim) workflow.

The robot switches between its normal gait and terrain skills according to nearby obstacles, available clearance, and foot support, allowing the team to search a wider range of terrain.

### 6. Fall detection and autonomous recovery

The quadrupeds use body attitude to detect a fall and select a recovery motion according to the surrounding clearance. Once back on their feet and stable, they replan and resume their search task.

### 7. Task command with a large language model

The AI command interface lets users query robot status, select search areas, assign tasks, change priorities, and cancel running assignments in natural language.

The language model uses tool calls to read maps, robot status, and task progress and propose a task based on the user's request. Reachability checks and human approval precede execution. The autonomous controllers handle path planning and motion.

Two modes are available.

- **Mock mode (default)** uses a local backend for basic command parsing, task assignment, and interaction. It works offline without an API key and can be used for demonstrations and tests.
- **API mode** accepts a configurable API base URL, model name, and API key. It supports services that implement OpenAI-compatible Chat Completions with tool calling.

Users can select a provider according to model capabilities, cost, and deployment needs. A locally hosted model is also an option if it provides the compatible interface.

### 8. Live visualization and performance evaluation

An embedded Webots navigation view and a separate browser console display maps, planned paths, trajectories, camera views, targets, and task status. The console offers both a team overview and individual robot views.

Independent simulation observers measure locomotion, navigation, target confirmation, coordination efficiency, and specialized skills. These measurements support algorithm comparisons and further development.

## System architecture

The system combines layered control with distributed coordination. Each robot runs its own perception, mapping, planning, and motion control. Radio connects the robots for shared observations and task coordination.

Team coordination and the optional language-model command interface build on the robots' onboard autonomy, linking low-level motion to high-level task decisions.

![Distributed architecture for heterogeneous robot search and rescue](docs/images/system-architecture-en.png)

### System components

| Component | Responsibilities |
| --- | --- |
| Perception and mapping | Read lidar, cameras, GPS, IMU, joint sensors, and foot sensors. Build occupancy grids and identify terrain and targets. |
| Autonomous planning and decisions | Frontier exploration, goal selection, A* planning, and search task management. |
| Multi-robot coordination | Radio messages, map sharing, task bidding, passage coordination, and handoffs. |
| Motion control | Quadruped gaits, skill transitions and recovery, and wheeled differential drive. |
| Operator interface | Live maps and status, natural-language interaction, assignments, and execution feedback. |
| Reinforcement learning | MuJoCo environments, PPO training, policy evaluation, and ONNX export. |
| Simulation and evaluation | Webots physics, independent motion measurements, rescue scoring, and metrics. |

### Control loop

Each robot updates its map from onboard observations and its motion state. The planner selects a goal for the current task and finds a path. The local controller turns that path into motion commands using terrain, obstacle, and teammate information. Robots exchange observations, coverage, and task messages and coordinate according to mobility and task cost. The quadrupeds execute commands with their usual gait or specialized skills. The wheeled robot follows paths with differential drive. Motion produces new observations that feed back into mapping and planning.

The optional language model reads the information published by the robots. When a user approves a task, the onboard controllers plan and execute it.

A separate Webots Supervisor records physical poses, contacts, target confirmations, and task completion for independent evaluation.

## Core methods

### 1. Quadruped motion control

A pretrained reinforcement-learning policy supplies the normal quadruped gait. The C++ controller runs it with ONNX Runtime to compute joint targets from the robot's current state and commanded velocity. The inputs include the following.

- Body angular velocity and the projection of gravity into the body frame
- Commanded forward velocity, lateral velocity, and yaw rate
- Joint positions and velocities
- The previous action and observation history

The policy updates joint targets at 50 Hz. The joint controller applies torque PD control at 500 Hz.

The PD control law is

$$
\tau_i=K_{p,i}(q_i^{*}-q_i)-K_{d,i}\dot{q}_i
$$

where $`q_i^{*}`$ is the target position for joint $`i`$, $`q_i`$ and $`\dot{q}_i`$ are its actual position and velocity, and $`K_{p,i}`$ and $`K_{d,i}`$ are the control gains. The output torque is clamped to the actuator limits.

High-frequency joint control tracks the targets generated by the gait policy and provides a common control layer for additional skills.

For the wheeled robot, a differential-drive controller converts commanded linear and angular velocities to wheel speeds for path tracking and turning.

### 2. Perception and occupancy-grid mapping

The robot transforms lidar observations into the world frame using simulated GPS and IMU and the sensor mounting offset. A two-dimensional occupancy grid at 0.10 m resolution accumulates free-space evidence along rays and occupied evidence at obstacle returns. Cells represent observed free space, obstacles, or unknown areas.

Multilayer and low-mounted lidar provide information about changes in height near the ground. The robot combines these observations with body attitude, joint kinematics, and foot contacts to assess terrain. These estimates inform obstacle detection, platform-specific traversability, and terrain skill selection.

### 3. Path planning and local motion control

A* searches the occupancy grid with the evaluation function

$$
f(n)=g(n)+h(n)
$$

where $`g(n)`$ is the accumulated path cost from the start to node $`n`$, and $`h(n)`$ estimates the remaining cost to the goal.

Along with distance, the planner accounts for the robot's footprint, obstacle inflation, and terrain cost. Quadrupeds and the wheeled robot can therefore take different routes to a goal.

While following a path, the local controller adapts to current lidar readings, body pose, and teammate positions. It can slow down, stop, turn, or replan near obstacles and in narrow passages. When stuck near a wall or an entrance, a local search and motion recovery mechanism seeks observed free space where the robot can safely move and turn.

![Live Webots navigation and onboard sensor views](docs/images/live-navigation.webp)

### 4. Frontier exploration and visual target confirmation

#### Frontier exploration

A frontier is a boundary between known free space and an unknown area. Robots extract candidate frontiers from the grid and rank search goals by expected information gain, travel cost, and teammate claims.

The system tracks mapping and visual search coverage separately. A robot can revisit an area that lidar has mapped and the camera has yet to inspect, reducing the chance of a missed target.

#### Visual detection and localization

Red cylindrical markers represent search targets. From each RGB image the detector extracts connected red regions and filters them by area, aspect ratio, and proximity to the image edges. It estimates distance from the known cylinder radius and apparent angular width.

$$
d=\frac{r}{\sin(\Delta\theta/2)}
$$

Here $`r`$ is the cylinder radius, $`\Delta\theta`$ is its angular width in the camera view, and $`d`$ is the estimated distance from the camera to the center of the marker. The marker radius is 0.20 m. Camera mounting, robot pose, and the bearing to the target determine the target's position in map coordinates.

#### Target confirmation

The robot associates detections across successive frames into candidate tracks and plans to a position with a suitable view.

Once close to the target and physically stable, it confirms the target through sustained visual observation. It records the confirmation on its own map and shares it with teammates in cooperative mode to reduce repeated search and confirmation.


### 5. Heterogeneous multi-robot coordination

#### Distributed radio and map fusion

The robots use Webots Emitter and Receiver devices to exchange identities, poses, occupancy observations, search coverage, target clues, and claims. Each maintains its own map and fuses the observations it receives from teammates. The fusion process preserves reliable local evidence and uses teammate observations to fill in areas the robot has yet to explore.

The robots also merge their visual coverage records to track team-wide search progress.

#### Heterogeneous task allocation

The team allocates tasks by bidding on estimated cost. Each robot estimates the cost of a search task from its current pose, map, path reachability, speed, and traversability, then coordinates task claims over radio.

The system scales path costs according to the platforms' different cruise speeds so that bids reflect expected travel time and terrain. The wheeled robot can move quickly over level ground, while the quadrupeds can extend the search into low passages and across steps and other difficult terrain.

#### Passage coordination

The robots use teammate poses, separation, and right-of-way rules to handle conflicts in confined spaces.

When two robots approach one another, corridor width and nearby free space determine how they pass. With sufficient room, both slow down and pass. In a corridor too narrow for simultaneous passage, the robot with lower priority waits or backs away, then resumes its task once the other has passed.

The controller monitors radio freshness. If teammate messages remain stale, the robots stop under the safety guard and reevaluate passage once communication resumes.

#### Task handoff and resumption

A robot that cannot continue because of a blocked route, motion fault, or another problem can release its unfinished task and broadcast the relevant clue or search area. Teammates evaluate reachability from their own maps and can take over the task while the affected robot is unavailable.

### 6. Reinforcement learning and specialized locomotion

The quadruped supplements its normal gait with specialized policies such as low-clearance walking and active stepping.

![Reinforcement learning and Sim2Sim deployment for specialized locomotion](docs/images/rl-pipeline-en.png)

#### MuJoCo training environment

The MuJoCo model reproduces the simulated SDUog structure and dynamics from Webots, including rigid-body masses and inertias, joints, collision geometry, and actuators. The two simulators use the same joint order and action mapping. The training environments cover low-body locomotion, low passages, and difficult terrain.

#### PPO residual policy

The specialized skills are trained with Proximal Policy Optimization (PPO). A kinematic reference gait generates the base joint trajectory. The learned policy adjusts the targets from observations.

$$
\mathbf{q}^{*}=\mathbf{q}_{\mathrm{ref}}+\Delta\mathbf{q}_{\mathrm{RL}}
$$

Here $`\mathbf{q}_{\mathrm{ref}}`$ is the reference gait's joint target and $`\Delta\mathbf{q}_{\mathrm{RL}}`$ is the learned joint residual.

The low-clearance and active-step policies take a 55-dimensional observation, produce 12 actions, and run at 50 Hz.

The reward accounts for velocity tracking, body attitude, stability, foot support, slip, non-foot contacts, and joint constraints. Training randomizes terrain, friction, starting pose, and selected dynamics parameters to improve adaptation across conditions.

#### Low-clearance walking

The low-clearance policy lowers the body and adjusts foot trajectories to keep walking under low overhead obstacles.

The robot assesses the obstacle ahead, overhead clearance, and exit conditions before engaging the skill. Once clear of the passage, it raises its body and returns to its normal gait to continue navigation.

#### Active stepping

The active-step policy adds extra foot lift to the reference gait for steps and near-ground obstacles that are difficult for the normal gait. Learned residuals adjust joint motion.

Low-mounted multilayer lidar detects changes in terrain height. The robot evaluates its attitude and foot support before engaging the skill, then monitors foot contacts and kinematics to determine whether the front and rear feet have cleared the terrain. It returns to its normal gait and continues searching after the rear feet cross and stable support is restored.

#### Sim2Sim deployment

MuJoCo-trained policies are exported to ONNX and run with ONNX Runtime in the C++ Webots controller. Training and deployment share observation definitions, joint mapping, action interfaces, and control frequency. Dedicated fixtures measure each skill in Webots, while autonomous rescue scenarios test how it integrates with navigation and search.

### 7. Skill control and autonomous recovery

A state machine coordinates the quadruped's normal gait, posture changes, low-clearance gait, active stepping, and self-righting.

During ordinary search, the robot follows its path using the normal gait. When onboard sensors identify terrain that calls for a skill, or when it gets an explicit skill request, the controller checks attitude, foot support, clearance, and nearby teammates before transferring control. After a fall, it selects a recovery motion from its body attitude and checks whether the surroundings allow the necessary roll and leg motion.

When a skill finishes, the controller initializes the normal gait's observation history and replans from the current pose and map before returning to search.

### 8. Language model and high-level task command

The command module uses language-model tool calls to turn natural-language requests into structured tasks.

![Language-model task command and safety checks](docs/images/ai-command-flow-en.png)

1. The user enters a request in the browser console.
2. The model calls state and event tools to learn about the current map, robots, and tasks.
3. A task proposal is generated from the request, with candidate robots evaluated for reachability and task cost.
4. The console shows the selected robot, goal, and task for human approval.
5. The approved structured task is delivered to the robot's controller.
6. The robot plans, moves, executes the task, and reports its status.

The interface supports navigation assignments, search at a specified location, area search priorities, cancellation, resumption of autonomous rescue, and a set of approved motion skills. The model interprets requests, reads task information, and proposes assignments. The robots handle planning, avoidance, and motion control.

Users can choose the default Mock backend or configure an OpenAI-compatible model service with tool calling.

![Task proposal in the live API command dashboard](docs/images/ai-command.webp)

*In the live command dashboard, an API-generated task proposal awaits operator approval.*

### 9. Live visualization and independent physical evaluation

The robot controllers continuously publish maps, paths, trajectories, target observations, and task state.

The Webots navigation view displays local robot information. The browser console brings published information together into a team overview and provides views of individual robots.

An independent Webots Supervisor measures the robots' physical state and relevant scene conditions to score navigation, rescue, terrain traversal, and specialized skills. The evaluation includes the following metrics.

- Targets confirmed and duplicate confirmations
- Search coverage
- Time to confirm all targets and total task time
- Distance traveled
- Minimum separation between robots
- Body attitude, foot support, and physical contacts
- Specialized skill outcomes

Common scenarios and metrics support comparisons between single-robot and multi-robot teams, comparisons between platforms, and ablations of individual modules.

## Experiments and performance

Experiments in Webots cover basic motion, single-robot rescue, coordinated multi-robot rescue, difficult terrain, and integrated disaster scenarios. The evaluation also includes matched comparisons and ablations for selected algorithms.

(Material from this section can be used in presentations.)

### 1. Autonomous rescue and integrated scenarios

| Scenario | Targets confirmed | Reachable-area coverage |
| --- | ---: | ---: |
| Single-robot rescue (stable baseline) | 3/3 | 98.19% |
| Research station | 4/4 | 98.52% |
| Earthquake-damaged research station | 6/6 | 97.06% |

The two research stations are the main demonstrations of mapping, path planning, heterogeneous coordination, terrain traversal, and target search. In the earthquake scenario, the three robots confirmed all six targets by 137.0 s, continued searching the remaining area, and finished at 267.8 s. The run recorded zero duplicate confirmations and zero high-body contacts. The minimum center-to-center separation was 1.84 m.

### 2. Multi-robot coordination comparison

The project compared three operating modes to assess the effect of coordination.

- **Single-robot autonomous rescue.** One robot maps and searches the scenario.
- **Independent two-robot rescue.** Both robots map, explore, and choose their own search tasks. Radio is used for passage safety.
- **Cooperative two-robot rescue.** The robots also share maps, coverage, and target clues, and coordinate task claims.

The three matched scenarios used the same map, target layout, and corresponding starting conditions within each comparison.

| Trial | Independent time to confirm all targets | Cooperative time to confirm all targets | Independent overlapping search area | Cooperative overlapping search area |
| --- | ---: | ---: | ---: | ---: |
| Seed 42 | 132.2 s | 36.6 s | 51.03 m² | 2.83 m² |
| Seed 43 | 132.2 s | 35.6 s | 51.24 m² | 3.25 m² |
| Seed 44 | 161.0 s | 35.6 s | 42.62 m² | 18.14 m² |

| Metric | Single robot | Independent pair | Cooperative pair |
| --- | ---: | ---: | ---: |
| Runs with all targets confirmed | 3/3 | 3/3 | 3/3 |
| Passed full mission acceptance | No | No | Yes |
| Duplicate confirmations per run | 0 | 3 | 0 |

Across the three matched scenarios, the cooperative pair confirmed all targets about 72–78% sooner and traveled about 33–44 m less than the independent pair. Shared observations and claims also reduced repeated search and duplicate confirmation.

Full mission acceptance requires all target confirmations, at least 90% coverage of reachable space, zero duplicate confirmations, compliance with motion safety checks, and a successful terminal state. The single-robot trials had insufficient coverage or took too long. The independent pair generated duplicate confirmations and kept searching. The cooperative pair passed all three trials.

### 3. Quadruped terrain traversal

Dedicated tests measure motion through low passages, right-angle steps, stairs, and rubble.

| Terrain | Quadruped result |
| --- | --- |
| Straight passage with 274 mm clearance | Traversed and returned to normal gait |
| Passage with 215 mm clearance | Clearance guard prevented entry |
| 25 mm right-angle step | Traversed |
| 35 mm right-angle step | Traversed |
| 45 mm right-angle step | Traversed |
| Four consecutive 25 mm steps | Traversed |
| Fixed rubble, 9–35 mm high | Traversed |

The quadruped met the expected outcome in these fixtures. The wheeled robot failed the corresponding right-angle step and stair acceptance checks, illustrating how the platforms differ on difficult terrain.

In a heterogeneous rescue test, the quadruped detected and climbed a step to search the raised area. The wheeled robot searched the level area. They completed the mission by sharing maps and task information.

### 4. Module ablations

Matched scenarios and starting conditions were used to test changes to task bidding and to disable learned residuals, local search, or autonomous recovery.

| Module | Ablation | Full system passes | Ablated system passes |
| --- | --- | ---: | ---: |
| Heterogeneous task bidding | Removed the speed weighting, retaining path cost and other terms | 2/2 | 1/2 |
| Active stepping | Set the learned residual to zero | 2/2 | 1/2 |
| Low-clearance walking | Set the learned residual to zero | 2/2 | 0/2 |
| Local search | Disabled local search | 2/2 | 0/2 |
| Autonomous recovery | Stopped motion after a fall and skipped self-righting | 2/2 | 0/2 |

In these tests, learned residuals improved the reference gait on steps and under low ceilings, and self-righting allowed a fallen robot to rejoin a rescue mission. Local search and heterogeneous task allocation also affected integrated mission outcomes. Some scenarios remain sensitive to start poses, terrain layout, and task execution order.

See the [experiment results and reproduction guide](docs/RESULTS.md) for more data, metrics, and commands.


## Environment and installation

### 1. Development environment

The project was developed and tested primarily on an Ubuntu 24.04 virtual machine.

| Software or tool | Version used in development |
| --- | --- |
| Ubuntu | 24.04 LTS (x86-64) |
| Webots | R2025a |
| GCC | 13 |
| CMake | 3.28 |
| Python | 3.12 |
| C++ | C++17 |
| ONNX Runtime | 1.20.1 CPU |

The repository contains the robot models, simulation scenes, pretrained policies, and ONNX Runtime for Linux x86-64.

Running the demos requires the simulation and build dependencies below. MuJoCo, PyTorch, ROS, and a GPU are optional for running the demos. The training workflow has its own Python environment.

### 2. Install basic dependencies

Install the build tools from an Ubuntu terminal.

```bash
sudo apt update
sudo apt install build-essential cmake python3 git
```

Use Webots R2025a to match the development environment. Other Webots releases may require changes to the models, controllers, or build configuration. [Webots R2025a download](https://github.com/cyberbotics/webots/releases/tag/R2025a)

### 3. Build the project

Download or clone the repository, then run the build from the Quadruped-SAR repository root.

```bash
bash scripts/build.sh
```

The script builds the controller and checks the project resources and programs.

If the build cannot find Webots, check the installation or set `WEBOTS_HOME` to the actual installation directory.

Build once before running the project. Rebuild after editing C++ controllers or shared headers. Documentation and image changes require no rebuild.

## Quick start and usage

Start with the integrated rescue demo, then try the dedicated scenarios for navigation, coordination, motion skills, and AI command.

### 1. Research station

```bash
python3 scripts/demo.py
```

The default demo launches a search-and-rescue team with two quadrupeds and a wheeled robot.

Open the browser console URL printed in the terminal to see live maps, trajectories, targets, camera views, and task status.

### 2. Earthquake-damaged research station

```bash
python3 scripts/demo.py --earthquake
```

This station has a disaster-themed layout and more targets than the default scenario.

Use the following command to show all three first-person camera views in Webots.

```bash
python3 scripts/demo.py --earthquake --camera all
```

### 3. Keyboard control for the quadruped

Run the basic flat-floor fixture to drive the quadruped manually.

```bash
python3 scripts/run.py --map motion --mode keyboard
```

Click in the Webots 3D view to give it keyboard focus.

| Key | Action |
| --- | --- |
| W / S | Move forward / backward |
| A / D | Step left / right |
| Q / E | Turn left / right |
| Space | Stop |

### 4. Autonomous navigation and obstacle avoidance

```bash
python3 scripts/run.py --map showcase --mode autonomous --live --realtime --hold --timeout 900
```

Watch the robot use lidar to build its map, plan a path, and go around obstacles.

### 5. Single-robot autonomous rescue

```bash
python3 scripts/run.py --map rescue --mode rescue --live --realtime --hold --timeout 1800
```

In this scenario the robot explores unknown areas, locates targets, and confirms them.

### 6. Heterogeneous multi-robot rescue

```bash
python3 scripts/run.py --map team --mode coop --fleet flat --live --realtime --hold --timeout 1400
```

Switch between the team overview and individual robot views in the browser console to observe shared maps, task allocations, and the search.

Dedicated scenarios also cover independent and cooperative search, narrow-corridor passing, radio outages, and task handoffs.

### 7. Quadruped motion skills

```bash
python3 scripts/evaluate_skills.py --interactive
```

This fixture lets you trigger quadruped skills from the keyboard.

| Key | Action |
| --- | --- |
| 1 / 2 | Lie down / stand up |
| 3 / 4 | Lower / raise the body |
| 5 | Lift the front-left leg |
| 6 | Raise the front of the body |
| 7 | Recover from a fall |
| Space | Emergency stop |
| U | Unlock after an emergency stop |
| G | Return to normal walking |

Use the fixture to get familiar with the skills before trying the difficult-terrain and autonomous recovery scenarios. The acceptance guide contains commands for low-clearance, active-step, stairs, rubble, and other motion tests.

### 8. AI task command

The default demonstration uses Mock mode.

```bash
python3 scripts/demo.py --earthquake --ai mock
```

Mock mode works offline without an API key and lets you try the basic command and task execution workflow.

To connect a language model service, run

```bash
python3 scripts/demo.py --earthquake --ai api
```

The project provides default DeepSeek settings. You can also use another OpenAI-compatible API that supports tool calling.

To configure another model, copy the example profile.

```bash
cp config/demo-ai.example.json config/demo-ai.local.json
```

Edit the API URL, model name, and related settings, then run

```bash
python3 scripts/demo.py --earthquake --ai api --config config/demo-ai.local.json
```

Supply the API key through the hidden terminal prompt or an environment variable.

Try requests like these in the browser console.

- Which robots are available and what are they doing?
- How many targets have been found?
- Why has this robot stopped moving?
- Ask sduog-a to prioritize searching the north area.
- Send a suitable robot to a position I specify.
- Cancel the current assignment and resume autonomous rescue.

Review and approve task proposals in the console to send them to the robots.

### 9. Running tips

- On a slower virtual machine, increase the command's `--timeout` if the GUI simulation needs more wall-clock time.
- If you lose sight of a robot after moving the camera, use **View → Restore Viewpoint** in Webots.
- Click the Webots 3D view before using keyboard controls.
- Use the relevant `--headless` entry point to collect experiment data without opening the GUI.
- Logs, maps, trajectories, and reports default to `results/`. Runs are saved separately, and you can remove their results when you no longer need them.

For more tests, parameters, operating instructions, and expected outcomes, see the [complete usage guide](docs/USAGE.md).

## Repository layout

The repository contains C++ robot controllers, Python simulation and training tools, and Webots scenes and models.

### 1. Directory structure

```text
Quadruped-SAR/
├── benchmarks/          # Selected scores, coordination data, and figures
├── common/              # Shared algorithms and control modules
├── config/              # AI model and other runtime settings
├── controllers/         # Robot controllers and independent physical scoring
├── plugins/             # Webots visualization
├── protos/              # Robot and environment models
├── scripts/             # Build, launch, evaluation, and scene generation tools
├── tests/               # Automated tests
├── training/            # RL environments, task configs, and policy weights
├── vendor/              # Third-party assets and runtime dependencies
├── worlds/              # Webots worlds
├── docs/                # Documentation, asset inventory, and licenses
├── CMakeLists.txt       # C++ build configuration
├── AGENTS.md            # Instructions for AI-assisted development
├── README.md            # Chinese project guide
└── README.en.md         # English project guide
```

The build and launch scripts create directories such as `build/` for binaries and `results/` for run artifacts.

### 2. Shared algorithms (common/)

This directory contains the main motion control, navigation, target search, and multi-robot coordination algorithms.

| File | Responsibilities |
| --- | --- |
| `navigation.hpp` | Occupancy grids, obstacle inflation, terrain cost, and A* planning |
| `rescue.hpp` | Frontier exploration, visual detection, clue association, and target confirmation |
| `team_radio.hpp` | Multi-robot radio and message handling |
| `cooperative_task.hpp` | Cooperative search, bidding, and task claims |
| `fleet_traffic.hpp` | Fleet passage coordination and safety guards |
| `peer_traffic.hpp` | Teammate status and close-range passage handling |
| `legged_skills.hpp` | Specialized quadruped motions and skill state management |
| `adaptive_recovery.hpp` | Fall detection, self-righting, and recovery control |
| `low_passage.hpp` | Low-passage detection and traversal |
| `active_step.hpp` | Terrain detection and active-step control |
| `mission_command.hpp` | Receiving, validating, and executing external tasks |
| `navigation_view.hpp` | Navigation state and live visualization data |
| `acceptance.py` | Basic motion evaluation |
| `wbt.py` | Helpers for parsing Webots world files |

For the core autonomous rescue algorithms, start with `navigation.hpp`, `rescue.hpp`, and the coordination modules.

### 3. Robot controllers (controllers/)

| File or directory | Responsibilities |
| --- | --- |
| `sduog_rl/sduog_rl.cpp` | Main controller that connects sensors, planning, task management, and motion |
| `sduog_rl/models/` | Quadruped normal-gait weights |
| `m0_supervisor/` | Basic motion testing and scoring |
| `m1_supervisor/` | Autonomous navigation testing and scoring |
| `rescue_supervisor/` | Single-robot search and low-passage evaluation |
| `team_supervisor/` | Dual-robot radio and coordination tests |
| `mission_supervisor/` | Integrated, heterogeneous, and disaster rescue evaluation |
| `terrain_supervisor/` | Difficult-terrain traversal evaluation |
| `skill_supervisor/` | Evaluation of specialized motions and learned policies |
| `showcase_view/` | Visual aids for integrated demonstrations |

Start with `sduog_rl.cpp` to see how the control modules fit together. The Supervisors focus on simulation measurements and physical scoring. The robots schedule their own rescue tasks.

### 4. Build, launch, and evaluation tools (scripts/)

| File | Responsibilities |
| --- | --- |
| `build.sh` | Build controllers and run project checks |
| `check_project.py` | Verify models, scenes, policy weights, and resource integrity |
| `run.py` | Launch Webots with the selected map and mode |
| `demo.py` | Launch either research station demo |
| `live_navigation.py` | Serve the live browser navigation and status console |
| `team_view.py` | Aggregate maps and target observations across robots |
| `ai_command.py` | Manage AI commands and assignments |
| `ai_model.py` | Connect to model services and handle tool calls |
| `evaluate_skills.py` | Test specialized quadruped motions |
| `evaluate_terrain.py` | Evaluate traversal and platform performance |
| `validate_low_gait.py` | Validate low-body locomotion |
| `validate_ai.py` | Test AI command behavior |
| `evaluate_m23.py` | Compare single-robot, independent pair, and cooperative pair search |
| `evaluate_m52.py` | Run integrated rescue comparisons and ablations |
| `summarize_m52.py` | Aggregate experiment data and calculate metrics |
| `plot_m52.py` | Generate figures from results |
| `disaster_scene.py` | Generate integrated disaster rescue scenes |
| `showcase_scene.py` | Generate the research station scene |
| `quake_scene.py` | Generate the earthquake-damaged research station scene |

This directory also includes other scene generators and dedicated validation tools. Some filenames retain their original development numbers.

### 5. Reinforcement learning (training/)

This directory provides the MuJoCo environments, PPO training program, task configurations, export tools, and trained policies.

- `training.run` provides model checks, training, evaluation, and export.
- `config.json` configures basic low-body locomotion.
- `passage.json` configures low-clearance traversal.
- `step.json` configures active-step training.
- `rear*.json` configures experimental rear-leg balance training.
- `requirements.txt` lists the Python training dependencies.
- `artifacts/` contains policy weights, PPO checkpoints, and interface metadata.

### 6. Simulation worlds (worlds/)

| World file | Purpose |
| --- | --- |
| `SAR_motion.wbt` | Basic motion on a flat floor |
| `SAR_small_showcase.wbt` | Autonomous navigation in a simplified layout |
| `SAR_small_m1_flat.wbt` | Navigation and obstacle avoidance on flat ground |
| `SAR_small_m1.wbt` | Navigation with low-profile obstacles |
| `SAR_small_m1_shifted.wbt` | Navigation with a perturbed obstacle layout |
| `SAR_small_disaster.wbt` | Small disaster environment |
| `SAR_medium_disaster.wbt` | Medium disaster environment |
| `SAR_large_disaster.wbt` | Large disaster environment |
| `SAR_small_rescue.wbt` | Single-robot autonomous rescue |
| `SAR_small_rescue_shifted.wbt` | Rescue under a perturbed layout |
| `SAR_small_rescue_empty.wbt` | False-positive test without targets |
| `SAR_small_team.wbt` | Team scenario and base for derived worlds |
| `SAR_sduog_skills.wbt` | Quadruped motion skill tests |

The Python generators build some of the terrain fixtures and both research stations at launch. Use `scripts/run.py` or `scripts/demo.py` to pass the necessary controller settings to Webots.

### 7. Where to start in the source

Run a feature that interests you, then follow its launcher to the controller and algorithm modules.

| Topic | Suggested starting point |
| --- | --- |
| Quadruped control | `sduog_rl.cpp`, `legged_skills.hpp` |
| Autonomous navigation and path planning | `navigation.hpp` |
| Visual detection and rescue | `rescue.hpp` |
| Multi-robot coordination | `team_radio.hpp`, `cooperative_task.hpp`, `fleet_traffic.hpp` |
| Reinforcement learning and motion skills | `training/`, `low_passage.hpp`, `active_step.hpp` |
| Language models and robots | `ai_model.py`, `ai_command.py`, `mission_command.hpp` |
| Visualization and frontend | `plugins/`, `live_navigation.py`, `team_view.py` |
| Simulation world design | `worlds/`, `protos/`, and the scene generators |
| Robot performance evaluation | The Supervisors and `evaluate_*.py` scripts |

When extending the project, start with an isolated feature and test it before integrating it into a full rescue scenario.


## Reinforcement learning and policy development

The repository ships the normal gait, low-clearance, and active-step policies ready for Webots. You can run the demos with the shipped models or use the MuJoCo training environment to develop additional skills.

### 1. Set up the training environment

Create a separate Python virtual environment for the training dependencies.

```bash
sudo apt install python3-venv

python3 -m venv .venv

source .venv/bin/activate
```

Install the CPU build of PyTorch and the remaining dependencies.

```bash
pip install --index-url https://download.pytorch.org/whl/cpu torch==2.8.0

pip install -r training/requirements.txt
```

The specialized policies were trained primarily on a CPU, so the workflow is accessible on machines without a dedicated GPU.

### 2. Check the training environment

Check the MuJoCo model and environment before training.

```bash
python -m training.run check --output results/training-model-check
```

Run a short PPO job to try checkpointing and export.

```bash
python -m training.run train --steps 1024 --output results/training-smoke
```

Export the checkpoint to ONNX.

```bash
python -m training.run export --checkpoint results/training-smoke/ppo-final.zip --output results/training-smoke/reexport.onnx
```

These commands exercise the training pipeline. A full policy requires a longer, task-specific training run.

### 3. Specialized policies

| Training task | Configuration | Objective |
| --- | --- | --- |
| Basic low-body gait | `training/config.json` | Learn a stable gait at reduced body height |
| Low-clearance walking | `training/passage.json` | Extend the low-body gait to overhead passages |
| Active stepping | `training/step.json` | Learn to lift the feet and traverse obstacles |
| Rear-leg balance | `training/rear*.json` | Experimental rear-foot support and balance |

Resume from the supplied checkpoints, or change the environment, rewards, and terrain to develop a different skill.

Rear-leg balance remains experimental. Stable autonomous bipedal walking remains open.

For details on training, model export, and Webots evaluation, see the [training reproduction guide](docs/TRAINING.md).

## Limitations and future work

The project brings together the main components of heterogeneous autonomous rescue in Webots. Perception, locomotion, and robustness remain areas for further research.

### 1. Move from simulated localization to SLAM

Robots currently use simulated GPS and IMU for pose estimation and lidar for online mapping. Reliable GPS may be unavailable inside buildings or other disaster environments. Lidar SLAM, visual SLAM, or multisensor localization would support autonomous navigation and mapping under more realistic conditions.

Potential extensions include multi-robot map registration, loop closure, and collaborative SLAM.

### 2. Improve visual perception and target recognition

The current search task uses red cylinders with a fixed appearance and size. The detector uses color segmentation and geometric ranging. Future work could use learned object detection, human pose estimation, infrared sensing, or RGB-D cameras to study target detection and localization under occlusion, variable lighting, and clutter.

These extensions would bring visual perception closer to the needs of real rescue tasks.

### 3. Improve navigation and exploration robustness

The system navigates and searches successfully in most tested scenarios. In some narrow passages, rubble, and complex obstacle layouts, it can stall, repeatedly yield, or search inefficiently. Improved local planning, dynamic obstacle prediction, 3D terrain modeling, and whole-body motion planning could help on difficult terrain.

Randomized maps, target layouts, and start poses would support testing the search strategy at a larger scale.

### 4. Extend reinforcement learning for quadruped control

The system uses a state machine to switch between a normal gait and specialized policies. Directions for further research include the following.

- Train a general locomotion policy for multiple terrains to reduce reliance on explicit skill transitions.
- Study learned control using vision or terrain height maps.
- Improve diagonal step traversal, step descent, extended rough rubble, and turning in low passages.
- Improve side-lying recovery, self-righting in confined spaces, and rear-leg balance.
- Explore imitation learning, motion priors, and hierarchical reinforcement learning for additional skills.

The MuJoCo environments, PPO program, and Sim2Sim interfaces provide a starting point for these experiments.

### 5. Improve heterogeneous team coordination

The team uses radio, map fusion, task bidding, and rule-based passage coordination. Further experiments are needed to establish performance as robot count and map size increase and radio conditions change.

Possible directions include distributed task allocation, multi-agent reinforcement learning, dynamic roles, and coordination under constrained communication.

### 6. Extend language-model task decisions

The language model currently queries status, interprets task requests, and supports operator interaction. The robot controllers handle navigation and motion. Future work could explore task decomposition, multistep planning, semantic maps, and decisions informed by previous missions. A vision-language model could also help interpret images, environmental semantics, and natural-language requests together.

### 7. Move from simulation to physical robots

Development and testing have taken place in simulation. A hardware deployment could explore ROS 2 integration, sensor processing, hardware control, and Sim2Real transfer of learned policies. It would need to account for sensor noise, radio latency, actuator limits, modeling errors, and physical safety.

The project is intended as a working, extensible reference for students exploring robotics, motion control, reinforcement learning, and multi-robot coordination. Individual modules can be studied and extended independently.

## Sources and licenses

The project grew out of Shandong University's *Intelligent Robotics Technology Practice I* course. It builds on the quadruped model and basic gait policy provided by the course and adds autonomous navigation, heterogeneous rescue, specialized learned motion, and language-model task command.

Some disaster scenes and target models were adapted from the [IEEE-SMCS 2025 search and rescue competition project](https://github.com/IEEE-SMCS/2025-ieee-smcs-competition-phase-1).

The project also uses Webots and its model assets, the MuJoCo physics engine, and the ONNX Runtime inference engine.

See [THIRD_PARTY.md](docs/THIRD_PARTY.md) for third-party sources and license terms.

## Closing remarks

This project spans motion control, perception, path planning, multi-robot coordination, reinforcement learning, and language models. We hope it provides a reference for future students in the course and a starting point for new robot capabilities.

Feedback, discussion, and further development are welcome.
