---
venue: IROS
year: 2022
repo: jianzhuozhuTHU__putn
url: https://github.com/jianzhuozhuTHU/putn
commit: a12c900
paper: "PUTN: A Plane-fitting based Uneven Terrain Navigation Framework"
languages: C++, Python 2
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/launch/demo.launch, docker/demo/run_demo.sh, docker/demo/run_demo.py, docker/demo/entrypoint.sh
base_image: osrf/ros:melodic-desktop-full-bionic
gpu_required: "no"
data: bundled (Gazebo uneven-terrain worlds map1/map2)
demo: "headless Gazebo closed loop: Scout 2.0 + HDL-32 sim, A-LOAM mapping, PF-RRT* global planner, GPR traversability, NMPC local planner + upstream controller driven via pty; goal (5,0) sent, robot must reach it"
run_command: docker build -t osrr/jianzhuozhuthu__putn:demo . && docker run --rm --name osrr_putn -e ROS_MASTER_URI=http://localhost:11359 osrr/jianzhuozhuthu__putn:demo
result: success
result_detail: "map1: goal reached (0.92 m) in 35 s, 184 global + 109 sub paths, planner logs \"The Robot has achieved the goal!!!\"; map2: goal reached (0.79 m) in 24 s"
fixes: added A-LOAM (pinned e51f88c) and casadi 3.5.5 (last Py2 wheel); headless launch (no gzclient/rviz/gnome-terminal); MPLBACKEND=Agg (MPC.py imports pyplot, no python-tk); A-LOAM map resolutions 0.03/0.05 as README advises (defaults too sparse, robot stalls); scripted teleop + goal + 'i' key through a pty for the tty-based controller.py
image_size: 3.23 GB
build_minutes: 2
work_minutes: 65
date: "2026-12-04"
---

## Summary

PUTN (PF-RRT* global planner + GPR traversability + NMPC local planner) was built in a ROS Melodic
Docker image together with A-LOAM, and its Gazebo simulation was run headless end to end. The default
container run drives the Scout 2.0 robot autonomously across the uneven "map1" terrain to a goal 5.5 m
away and prints `[demo] RESULT: PASS`. The same demo passed on "map2". CPU only.

## Repository

- `src/putn/putn_planning` (package `putn`): PF-RRT* (`global_planning_node`) and `local_obs_node`.
- `src/putn/putn_gpr` (package `gpr`): GPR over tree samples, publishes `/surf_predict_pub`.
- `src/putn/putn_mpc` (package `local_planner`, Python 2 + CasADi): `local_planner.py`/`MPC.py`,
  and `controller.py` (keyboard teleop needing a tty; `i` = autonomous mode).
- `putn_map` (Gazebo worlds), `putn_launch`, `putn_waypoint_generator`, `putn_rviz_plugins`,
  `scout_simulator` (Scout 2.0 with HDL-32 Gazebo lidar).
- External dependency: A-LOAM (not in repo). No Dockerfile, no tests.

## Steps

1. Read README/launch files. `simulation.launch` needs gzclient, rviz and `gnome-terminal` windows
   for `local_planner.py`/`controller.py`, and a human to drive, click a 3D goal and press `i`.
2. Dockerfile on `osrf/ros:melodic-desktop-full-bionic` (its apt source is the ROS snapshot repo
   with a valid key; no key fix needed): ompl, rviz_visual_tools, velodyne simulator,
   gazebo_ros_control, controllers, lms1xx, Ceres; `pip install casadi==3.5.5`; A-LOAM cloned at
   e51f88c; `catkin_make` built every target first time (~30 s), image build about 2 min.
3. `docker/launch/demo.launch`: headless copy of `simulation.launch`. `docker/demo/run_demo.py`
   runs the upstream `controller.py` on a pty, sends keys, publishes the goal on `/goal`,
   and monitors TF `world->base_link`.
4. Run 1: `The start point can't be projected` forever. The lidar cannot see the ground under the
   robot, which is why the README asks you to drive with the keyboard first. Added scripted teleop
   (`w`/`x` for 4 s each) until the PF-RRT* tree appears.
5. Run 2: tree, global/sub paths and GPR output OK, but `local_planner.py` died:
   `ImportError: No module named _tkinter` (MPC.py imports matplotlib.pyplot). Fixed with
   `ENV MPLBACKEND=Agg`.
6. Run 3: NMPC is running and the robot moves about 1.5 m, then stalls. `start point can't be projected`
   dominates with the A-LOAM default map resolution (0.2/0.4). The README's "PS" recommends
   `mapping_line_resolution` 0.03 and `mapping_plane_resolution` 0.05; the demo launch now runs the A-LOAM
   nodes inline with those values.
7. Runs 4/5 (map1) and 6 (map2): PASS.

## Result

```
[demo] PF-RRT* tree messages: 74
[demo] goal sent: (5.00, 0.00); start (-0.51, -0.05, -1.11), dist 5.51 m
[demo] autonomous mode on
[demo] t= 10s pos=(-0.44, -0.24, -1.11) dist_to_goal=5.44 travelled=0.93 local_plans=300
[demo] t= 20s pos=(0.46, -1.74, -1.11) dist_to_goal=4.87 travelled=3.06 local_plans=609
[demo] t= 30s pos=(3.70, -1.33, -1.11) dist_to_goal=1.86 travelled=6.34 local_plans=904
[demo] final pos=(4.92, -0.91, -1.03) dist_to_goal=0.92 min_dist=0.92 travelled=7.68 m in 35 s
[demo] global_path msgs=343 gpr msgs=335 local_plan msgs=1052
[demo] RESULT: PASS (scene map1, goal reached within 1.0 m in 35 s)
[demo] --- global_planning_node (PF-RRT*) message counts ---
    184 Get a global path
    109 Get a sub path
      1 achieved the goal
    435 start point can't be projected
Current size of tree: 2238
```
map2 (`-e SCENE=map2`): `final pos=(4.21, 0.06, -1.12) dist_to_goal=0.79 ... in 24 s`,
`RESULT: PASS`, 169 global paths, 1 "achieved the goal".

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jianzhuozhuTHU__putn.git
cd jianzhuozhuTHU__putn
docker build --progress=plain -t osrr/jianzhuozhuthu__putn:demo .
docker run --rm --name osrr_putn -e ROS_MASTER_URI=http://localhost:11359 osrr/jianzhuozhuthu__putn:demo
docker run --rm --name osrr_putn -e SCENE=map2 -e ROS_MASTER_URI=http://localhost:11359 osrr/jianzhuozhuthu__putn:demo
# full logs: add -v $PWD/out:/out ; options: GOAL_X, GOAL_Y, TIMEOUT, GOAL_TOL
```
About 1.5 to 2 minutes per run (Gazebo startup, teleop phase, about 30 s of navigation).

## Limitations / notes

- Positions are in the A-LOAM `world` frame (the lidar pose at spawn), not Gazebo's frame.
- Success means the robot is within 1 m of the goal (the planner's own `goal_thre` is 1.0 m);
  the planner also logged "The Robot has achieved the goal!!!" in both scenes. Only one goal per
  scene was tested; the paths are not compared with the paper's numbers.
- "start point can't be projected" warnings come before and during the motion (sparse map under the
  robot), as upstream.
- The real-robot bringup (Ouster OS0-128, Scout 2.0) was not tested. Lidar is simulated on CPU
  (`gpu=false`); no GPU is used or needed. rviz/gzclient visualization needs X11 (see Dockerfile header).
- Upstream `.travis.yml` and a prebuilt `putn_rviz_plugins/lib/librviz_plugins.so` are tracked but not used.
