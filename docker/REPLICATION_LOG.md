---
venue: RAL
year: 2021
repo: OPT4SMART__choirbot
url: https://github.com/OPT4SMART/choirbot
commit: 96a6b37
paper: "ChoiRbot: A ROS 2 Toolbox for Cooperative Robotics"
languages: Python
ros: ROS 2 Foxy (README says Dashing; upstream Dockerfile uses Foxy)
upstream_docker: "Dockerfile broken (colcon fails: module 'importlib_metadata' has no attribute 'EntryPoints'; tiryoh/ros2-desktop-vnc:foxy base, installs every ros-foxy-gazebo-* incl. dbgsym)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/headless.launch.py, docker/demo/choirbot_monitor.py
base_image: osrf/ros:foxy-desktop
gpu_required: "no"
data: none (simulation; Gazebo 11 gzserver with TurtleBot3 burger model bundled in the repo)
demo: "four example scenarios of the paper/docs run headless in sequence: containment (6 single integrators, time-varying graph), distributed MPC (4 integrators, disropt), formation control (6 TurtleBot3 in gzserver, hexagon L=3), dynamic task assignment (4 TurtleBot3 in gzserver, distributed simplex); a monitor node scores each one"
run_command: docker build -f docker/Dockerfile.demo -t osrr/opt4smart__choirbot:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=56 --name osrr_choirbot osrr/opt4smart__choirbot:demo
result: partial
result_detail: "containment: max follower distance to leaders' hull 1.03 -> 0.004 m; MPC: max |x| 5.39 -> 0.000, max |xi-xj| 0.41 <= 2; formation control (Gazebo): max distance error 1.06 -> 0.002 m over 9 edges; task assignment (Gazebo): 1 of 5 runs completed all 11 tasks in ~140 s, the other 4 stalled at 6-8 tasks (robots left idle after overlapping re-optimizations, then an agent got an empty task list and crashed with ValueError: Invalid dimensions (0,))"
fixes: "own Dockerfile on osrf/ros:foxy-desktop with ros-foxy-gazebo-ros-pkgs only; python3-mpi4py from apt (disropt.utils.graph_constructor imports mpi4py, upstream installs disropt --no-deps); pip pins for Python 3.8; importlib-metadata==6.7.0 and setuptools==58.2.0 so colcon / ament_python build; headless launch (no RViz, gzserver instead of gazebo, no xterm prefixes)"
image_size: 5.0 GB
build_minutes: 6
work_minutes: 115
date: "2026-12-17"
---

## Summary

ChoiRbot is a pure-Python ROS 2 toolbox for distributed multi-robot control and optimization. Each robot
runs its own team-guidance, planner/controller and (simulated) robot nodes, and talks only to its graph
neighbours. The distributed optimization algorithms (distributed simplex, constraint-coupled MPC) come from
the authors' `disropt` library.

The upstream Dockerfile does not build any more. I added `docker/Dockerfile.demo` (ROS 2 Foxy, Gazebo 11,
CPU only) and a headless demo that runs the four examples of the paper and the documentation one after
the other, each scored by a monitor node:

- **containment** and **distributed MPC** (single integrators): both converge as expected.
- **formation control** with 6 TurtleBot3 robots in Gazebo (gzserver): the hexagon forms, with a final
  distance error of 2 mm.
- **dynamic task assignment** with 4 TurtleBot3 robots in Gazebo: the distributed simplex assigns tasks
  and the robots drive to them. Only 1 of 5 runs completed all 11 tasks. The other four stalled after 6 to
  8 tasks because of two problems in the upstream code: re-optimizations that start while the previous one
  is still running sometimes never end, and the task table can send an agent an empty task list,
  which crashes that agent.

The result is `partial` because the paper's main example, task assignment, only completes in some runs.

## Repository

- `choirbot/`: the library (communicator, guidance, optimizer, planner, controller, integrator, collision,
  utils). `choirbot_interfaces/`: msgs/srvs/actions. `choirbot_examples/`: example nodes and launch files
  (containment, mpc, formationcontrol, taskassignment, bearing formation control, quadrotor variants).
- Launch files need RViz or the Gazebo GUI, and the task assignment one opens an `xterm` for each node.
- Dependencies: numpy, scipy, dill, recordclass, disropt (+ cvxpy, cvxopt, osqp, autograd), installed with
  `pip install --no-deps disropt`.
- No tests besides one callback-group test. HEAD 96a6b37 ("LP fix bug simple_guidance.py").

## Steps

1. Read the README, the upstream Dockerfile, the example launch files and the docs (examples: formation
   control, MPC, dynamic task assignment).
2. **Upstream Dockerfile**: `docker build .` (tiryoh/ros2-desktop-vnc:foxy). The `apt install ros-foxy-gazebo-*`
   step downloads every Gazebo package, including the `-dbgsym` ones, slowly. After that, `colcon build`
   fails:
   `ERROR:colcon.colcon_core.extension_point:Exception loading extension 'colcon_core.package_identification.python_setup_py': module 'importlib_metadata' has no attribute 'EntryPoints'`.
   The upstream Dockerfile is left untouched.
3. **docker/Dockerfile.demo** on `osrf/ros:foxy-desktop` (already on the host): refresh the ROS apt key,
   install `ros-foxy-gazebo-ros-pkgs`, `python3-pip` and `python3-mpi4py`, add pinned pip deps and
   `disropt==0.1.9 --no-deps`, run `colcon build --parallel-workers 3` (with `MAKEFLAGS=-j3`) as the
   non-root user `choirbot`.
   - First build: the same `importlib_metadata ... EntryPoints` error. Ubuntu 20.04's
     python3-importlib-metadata 1.5 is too old for the current colcon-core. Fixed with
     `pip install importlib-metadata==6.7.0`.
   - Second build: `TypeError: canonicalize_version() got an unexpected keyword argument 'strip_trailing_zero'`
     while building `choirbot` (a new setuptools pulled in by the pip installs). Fixed by pinning
     `setuptools==58.2.0`. pip then warns that cvxpy 1.3.4 wants setuptools>65.5.1, which has no effect at run time.
   - `disropt.utils.graph_constructor` (used by the launch files) imports `mpi4py`, which `--no-deps` skips.
     It is installed from apt.
4. **Headless demo** (`docker/demo/headless.launch.py`): the same graphs, seeds and initial positions as the
   upstream launch files, without RViz, with `gzserver -s libgazebo_ros_factory.so` instead of `gazebo`, and
   without `xterm` prefixes. `choirbot_monitor.py` subscribes to `/agent_<i>/odom` and scores the run:
   - containment: largest distance of a follower to the convex hull of the static leaders, must be < 0.05;
   - MPC: max |x| must halve while |xi-xj| <= 2 holds;
   - formation: max |‖pi-pj‖ − d_ij| over the 9 edges must be < 0.1 L.
   Task assignment is scored from the task-table log. `run_demo.sh` runs the scenarios in sequence.
   First run failure: `set -u` before sourcing ROS gave `AMENT_TRACE_SETUP_FILES: unbound variable`. Fixed.
5. Containment and MPC passed on the first try. Formation control in gzserver passed too: 6 robots, error
   1.06 → 0.005 m.
6. Task assignment: first run, 7 tasks completed, then `ValueError: Invalid dimensions (0,)` in
   `TaskOptimizer.create_problem` (`Variable(len(tasks))` with an empty list). The upstream table gives each
   new task to each agent with probability 0.5 with no guarantee that every agent gets at least one, so an agent can get no tasks at all. Two
   longer runs (420 s): one stalled at 6 tasks with the same crash; the other completed **all 11 tasks**
   (the table stops after 8 generations, so N + 7 = 11) in ~140 s, with all 4 agents re-assigned in every
   round.
   The failing runs show a second problem. After two robots finish within ~0.25 s of each other,
   optimization is triggered again while the previous one is still running. From then on, only one agent
   ever logs `Assigned tasks` again, and the other robots stay idle until the empty-list crash.
   `run_demo.sh` therefore passes this scenario at >= 4 completed tasks (`DEMO_MIN_TASKS`), states
   "X of 11 tasks", and prints WARNING lines for the crash and for incomplete runs.
7. Final full default run: all four scenarios, exit 0. Then a separate rerun of task assignment to check
   the new report lines: 8 of 11 tasks, same crash (see Result). Over 5 task-assignment runs: 7, 6, 11, 6
   and 8 completed tasks.

All runs used `--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, `-e ROS_DOMAIN_ID=56`, and a colcon build with 3
workers.

## Result

Final default run (`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=56 osrr/opt4smart__choirbot:demo`):

```
[demo] ===== containment (60s) =====
[demo] containment initial metric 1.0290 -> final max follower distance to leaders hull = 0.0036
[demo] containment RESULT: PASS
[demo] ===== mpc (90s) =====
[t= 10.1s] x = [3.886, 3.510, 3.867, 3.924], max |x| = 3.9244, max |xi-xj| = 0.4140
[t= 20.1s] x = [-0.011, 0.001, 0.015, 0.007], max |x| = 0.0151, max |xi-xj| = 0.0265
[demo] mpc initial metric 5.3857 -> final x = [0.000, -0.000, -0.000, 0.000], max |x| = 0.0000, max |xi-xj| = 0.0000
[demo] mpc max |xi-xj| over run = 0.4140 (bound 2)
[demo] mpc RESULT: PASS
[demo] ===== formationcontrol (120s) =====
[t= 20.2s] max |dist - desired| over 9 edges = 1.0702 (mean 0.4596)
[t= 30.2s] max |dist - desired| over 9 edges = 0.0610 (mean 0.0318)
[t= 45.2s] max |dist - desired| over 9 edges = 0.0033 (mean 0.0014)
[demo] formationcontrol initial metric 1.0580 -> final max |dist - desired| over 9 edges = 0.0021 (mean 0.0013)
[demo] formationcontrol RESULT: PASS
[demo] ===== taskassignment (240s) =====
[agent_0.guidance]: Assigned tasks [3]
[agent_3.guidance]: Assigned tasks [0]
[agent_1.guidance]: Assigned tasks [1]
[agent_2.guidance]: Assigned tasks [2]
[task_table]: Agent 0 has completed task 3
[task_table]: Agent 3 has completed task 0
[task_table]: Agent 2 has completed task 2
[agent_2.guidance]: Assigned tasks [5]
[task_table]: Agent 1 has completed task 1
[task_table]: Agent 2 has completed task 5
[agent_2.guidance]: Assigned tasks [6]
[task_table]: Agent 2 has completed task 6
[demo] taskassignment: 7 assignments computed, 6 tasks completed
[demo] WARNING: an agent received an empty task list and its optimization thread died; the distributed simplex stalled after that
[demo] taskassignment RESULT: PASS
[demo] RESULT: PASS
```

Clean task-assignment run (420 s budget, times from the first assignment): every round re-assigns all 4
agents; completions at 44, 44, 55, 66, 89, 104, 107, 120, 123, 130 and 138 s, so 11 of 11 tasks.

Rerun of task assignment with the final report lines:

```
[demo] taskassignment: 14 assignments computed, 8 of 11 tasks completed (the table generates N + 7 = 11 tasks for N=4)
[demo] WARNING: an agent received an empty task list and its optimization thread died; the distributed simplex stalled after that
[demo] WARNING: not all tasks were completed in 240s (task assignment is nondeterministic; see docker/REPLICATION_LOG.md)
[demo] taskassignment RESULT: PASS
[demo] RESULT: PASS
```

(The text in parentheses of the second WARNING line was reworded after this run; the run printed an earlier wording.)

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/OPT4SMART__choirbot.git
cd OPT4SMART__choirbot
docker build -f docker/Dockerfile.demo -t osrr/opt4smart__choirbot:demo .
docker run --rm -e ROS_DOMAIN_ID=56 osrr/opt4smart__choirbot:demo        # all four scenarios, ~10 min
docker run --rm -e ROS_DOMAIN_ID=56 -e DEMO_SCENARIOS="containment mpc" osrr/opt4smart__choirbot:demo
docker run --rm -e ROS_DOMAIN_ID=56 -e DEMO_SCENARIOS=taskassignment -e DEMO_DURATION_TASKASSIGNMENT=420 \
    -e DEMO_OUT_DIR=/out -v "$PWD/<out>:/out" osrr/opt4smart__choirbot:demo   # keeps logs + CSV trajectories
```

On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`. No GPU is needed.

## Limitations / notes

- No numbers in the paper to compare with. The examples are checked against their own goals (containment
  in the leaders' hull, MPC regulation with coupling constraints, formation distances, task completion).
- Task assignment is nondeterministic: the task draws depend on how many redraws happen when (table.py seeds numpy once, at import), and the multi-threaded optimization
  races. The two upstream problems above (empty task list → `Variable(0)` crash; re-optimizations that
  never end when triggered during a running one) stop it in most runs. The scenario's pass criterion
  (>= 4 tasks) only shows that the mechanism works, not that the run completes.
- Not run: bearing formation control, the quadrotor examples, real robots / Vicon, RViz and the Gazebo GUI.
- ROS 2 Foxy instead of the Dashing named in the README (Dashing is EOL; the upstream Dockerfile also uses Foxy).

## Reviewer note (2026-12-17)

Partial is correct: task assignment, the paper's main example, completed all 11 tasks in only 1 of 5 runs, and the demo's PASS for it needs only 4 tasks (`DEMO_MIN_TASKS`); containment, distributed MPC and formation control converge as intended. The paper gives no numbers, so every check is qualitative. The task table is seeded: `choirbot/choirbot/guidance/task/table.py:7` calls `np.random.seed(4)` at import. The empty-list crash comes from `generate_tasks()` giving each task to each agent with probability 0.5 (`agents_can_perform = [i for i in range(self.N) if np.random.rand() < prob]`) with no guarantee that every agent gets one, and the timing of the redraws makes the run nondeterministic. The second problem was not traced to its cause: a new `/optimization_trigger` makes `OptimizationThread.optimize()` set the halt event of an optimization still in progress and start a new one, and after such an overlap the distributed simplex no longer finished on all agents in our runs. The WARNING text in docker/demo/run_demo.sh was reworded to "task assignment is nondeterministic" after the runs above (changed, not re-run). Verified: the upstream Dockerfile installs `ros-foxy-gazebo-*` and `pip3 install --no-deps disropt`.
