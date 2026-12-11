# erdem_g1_ws — Unitree G1 EDU workspace

Independent of ~/g1_catr_ws and ~/erdem_jackal_ws. ~/.bashrc is never touched or sourced by the G1 shells.

## Fresh setup (Ubuntu 24.04, ROS 2 Jazzy)
Tracked in git: `src/g1_description`, `src/g1_moveit_config`, `src/g1_arm_bridge`, `scripts/`, `config/`, `patches/`, `deps.repos`, this README. Everything else (third-party sources, MuJoCo, build outputs, the venv) is rebuilt as below.

1. **System packages** (ROS Jazzy desktop + MoveIt, ros2_control, rmw_cyclonedds are assumed): `sudo apt install libglfw3-dev python3.12-venv ros-jazzy-moveit-setup-assistant ros-jazzy-pinocchio libyaml-cpp-dev libspdlog-dev libfmt-dev libboost-all-dev libeigen3-dev cmake`
2. **Clone**: `git clone https://github.com/erdembahadir/erdem_g1_ws ~/erdem_g1_ws && cd ~/erdem_g1_ws && vcs import < deps.repos`
   then `touch deps/COLCON_IGNORE` and `git -C deps/unitree_ros sparse-checkout set robots/g1_description` (optional, saves space).
3. **MuJoCo 3.3.6** (no pip, no system install):
   `mkdir -p deps/mujoco && cd deps/mujoco && curl -fLO https://github.com/google-deepmind/mujoco/releases/download/3.3.6/mujoco-3.3.6-linux-x86_64.tar.gz && echo "049204172901afad251070385a6badf46d795ebe47403d093f8469557eeeab5a  mujoco-3.3.6-linux-x86_64.tar.gz" | sha256sum -c && tar xzf mujoco-3.3.6-linux-x86_64.tar.gz`
3b. **zenoh-bridge-ros2dds 1.10.2** (only for the real-robot link; no system install): `mkdir -p deps/zenoh && cd deps/zenoh && curl -fLO https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/1.10.2/zenoh-plugin-ros2dds-1.10.2-x86_64-unknown-linux-gnu-standalone.zip && echo "d6c3ff1c6886b9a284dd2b192a0acbdd5240aea266ad07e8febfcc0b6bce06bc  zenoh-plugin-ros2dds-1.10.2-x86_64-unknown-linux-gnu-standalone.zip" | sha256sum -c && unzip zenoh-plugin-ros2dds-1.10.2-x86_64-unknown-linux-gnu-standalone.zip -d bin1.10.2`
4. **Patch unitree_mujoco**: `cd deps/unitree_mujoco && git apply ../../patches/unitree_mujoco.local.patch && ln -sfn ../../mujoco/mujoco-3.3.6 simulate/mujoco`
5. **Build order** (do the CMake builds in a clean environment, ROS *not* sourced: `env -i HOME=$HOME PATH=/usr/local/bin:/usr/bin:/bin bash --noprofile --norc`):
   1. *unitree_sdk2*: `cd deps/unitree_sdk2 && mkdir build && cd build && cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics -DBUILD_EXAMPLES=ON && make -j$(nproc) && sudo make install`
   2. *CycloneDDS 0.10.2* (Python bindings only): `cd deps/cyclonedds && mkdir build && cd build && cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/erdem_g1_ws/deps/cyclonedds/install -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_IDLC=ON -DENABLE_SSL=NO -DCMAKE_C_FLAGS="-U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0" && make -j$(nproc) && make install`
   3. *Python venv*: `python3 -m venv .venv_sdk2 && CYCLONEDDS_HOME=$HOME/erdem_g1_ws/deps/cyclonedds/install .venv_sdk2/bin/pip install -e deps/unitree_sdk2_python` (if the cyclonedds wheel was cached from another build: `pip install --force-reinstall --no-cache-dir --no-deps cyclonedds==0.10.2`)
   4. *ROS 2 packages*: `scripts/g1_shell.sh sim`, then inside it `cd ~/erdem_g1_ws && colcon build --symlink-install --packages-up-to unitree_hg unitree_go unitree_api && colcon build --symlink-install`
   5. *unitree_mujoco simulator*: `cd deps/unitree_mujoco/simulate && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make unitree_mujoco -j$(nproc)` (the upstream `jstest` target does not compile; build only `unitree_mujoco`)
6. **Run**: `scripts/run_sim.sh` (terminal 1), then `scripts/run_bridge_stack.sh` (terminal 2; = `ros2 launch g1_moveit_config sim.launch.py` inside `g1_shell.sh sim`, with PID file and guard); stop with `scripts/g1_stop_all.sh`. Details below.

## Agent rules (process management, single /lowcmd publisher)
**Never run two command publishers.** (`/api/*`: only `scripts/tools/g1_motion_switcher.py`, by hand.) `/lowcmd` (and `/dex3/*/cmd`, `/arm_sdk`) must have exactly one publisher: on the real robot a second one is dangerous.
- Start and stop **only** through the scripts: `scripts/run_sim.sh`, `scripts/run_bridge_stack.sh` (MoveIt + bridge against the simulator), `scripts/g1_stop_all.sh`, `scripts/g1_status.sh`. **Never use `pkill`, `killall` or `pgrep -f`/pattern matching on command lines** (it kills your own shell, because the pattern is in your own command line, and it hits other people's processes).
- `run_sim.sh` / `run_bridge_stack.sh` write PID files to `.run/` (pid, process group, start time, exe, command; gitignored) and refuse to start a second instance of the same component. `g1_stop_all.sh` only touches processes whose PID file matches `/proc/<pid>` exactly (alive, mine, same start time, same cmdline and exe): SIGINT to the process group, 5 s, SIGTERM, 3 s, SIGKILL as last resort. `--dry-run` shows what it would do. Orphans (my `unitree_mujoco` / `g1_arm_bridge` / `move_group` without a PID file) are only reported; `--include-orphans` stops them (pid only, exact exe path match; this can also hit a `move_group` of another workspace).
- `g1_status.sh` lists the components, orphan candidates and, inside a g1 shell, the publisher count and node names on `/lowcmd`, `/arm_sdk`, `/dex3/{left,right}/cmd`. Check it before starting anything that publishes.
- Keep test commands free of the names of processes you are about to stop; run helpers from script files, not from long inline commands.
- **In-node guard** (`g1_arm_bridge`, parameter `single_publisher_guard`, default true): the bridge creates its `/lowcmd` and `/dex3/*/cmd` publishers only after waiting 1 s for discovery and finding no other publisher on them; otherwise it logs FATAL naming the other publisher(s) and exits with code 2 without ever publishing (so a refused second instance does not disturb the running one). While running it checks every 0.5 s: if another publisher appears it stops publishing at once, logs FATAL and shuts down. Ownership is decided by count (one endpoint with its own node name per topic), because `rmw_cyclonedds` GIDs do not match rclcpp's. Both bridges would stop if two are started in the same instant. Test: `scripts/tools/g1_guard_test.py` (inside a g1 shell with simulator + one bridge running): a second bridge refuses (exit 2, 1.8 s, first one undisturbed at 501 Hz); a dummy publisher (endpoint only, never sends) makes the running bridge stop within 0.3 s of the last message and remove its publishers after 0.5 s; a bridge started while a foreign publisher exists refuses. All pass.

## Layout
- `src/`      ROS 2 packages; `src/third_party/unitree_ros2` (cloned). `deps/COLCON_IGNORE` keeps colcon out of deps/
- `deps/`     third-party sources (git clones, NOT tracked; see deps.repos and Fresh setup)
- `patches/`  local patches (unitree_mujoco) and build-flag notes
- `config/`   `cyclonedds_lo.xml` (sim, iface `lo`), `cyclonedds_real.xml` (iface `enp12s0`)
- `docker/`   Orin container files (observer, see "Real robot")
- `scripts/`  `g1_shell.sh` (clean launcher: sim|real|wifi), `sdk2_run.sh` (run unitree_sdk2 C++ binaries with their bundled DDS libs), `run_sim.sh`, `run_bridge_stack.sh`, `g1_stop_all.sh`, `g1_status.sh`, `lib/procmgr.sh` (PID-file process management)
- `.run/`     PID files (gitignored)
- `.venv_sdk2/` Python 3.12 venv (with pip)

## Installed components
| Component | Path | Commit / version |
|---|---|---|
| unitree_sdk2 (C++) | deps/unitree_sdk2, build in `build/`; **installed** to `/opt/unitree_robotics` (lib: libddsc/libddscxx 0.10.2 bundled, libunitree_sdk2.a; cmake config in lib/cmake/unitree_sdk2) | b7fec6020eb93d4c059a6edf19905e12a75a8d3d (2.0.2-80) |
| CycloneDDS C lib | deps/cyclonedds, installed to deps/cyclonedds/install | 9995905bce6c4cf9f740d6438bbf7fcfd1c83dfd, tag 0.10.2 (matches the Python pin and the SDK's bundled libs). Built with `-U_FORTIFY_SOURCE -D_FORTIFY_SOURCE=0` (see Notes) |
| unitree_ros2 | src/third_party/unitree_ros2 (only `cyclonedds_ws/src/unitree/{unitree_api,unitree_go,unitree_hg}` and `example/src` are built; its cyclonedds/rmw steps are Foxy-only and unused; Jazzy apt RMW is used) | 668d1ec5a05d1c38d3306bdca7d59f2ba3581a88 (2026-07-02) |
| unitree_mujoco (C++ simulator) | deps/unitree_mujoco/simulate, binary `build/unitree_mujoco` | 1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d (2026-09-07) |
| MuJoCo C library | deps/mujoco/mujoco-3.3.6 (official linux-x86_64 release, sha256 049204172901afad251070385a6badf46d795ebe47403d093f8469557eeeab5a, verified against the GitHub release digest); symlink `deps/unitree_mujoco/simulate/mujoco`. No pip/system install, 3.3.6 as unitree_mujoco's README expects | 3.3.6 |
| unitree_ros (URDF source, sparse: only `robots/g1_description`) | deps/unitree_ros | 157ff950351e5f535e03c5d85a16b7d594b3dbcc (2026-11-13) |
| unitree_sdk2_python | deps/unitree_sdk2_python (editable install in .venv_sdk2) | 814556d15970dd2ecf1c9984e845ca02ab07e206 |
| cyclonedds (Python) | .venv_sdk2 | 0.10.2 (pinned by unitree_sdk2_python), built against the local 0.10.2 C lib |

## Usage
    scripts/g1_shell.sh sim          # loopback DDS, domain 0, RMW cyclonedds
    scripts/g1_shell.sh sim --py     # + .venv_sdk2, CYCLONEDDS_HOME, local libddsc
    scripts/g1_shell.sh real [--py]  # DDS on enp12s0
Non-interactive: `G1_CMD='ros2 topic list' scripts/g1_shell.sh sim`.

## DDS library rules
- Jazzy's CycloneDDS is 0.10.5 (`/opt/ros/jazzy`); the SDK, the local build and the Python binding are 0.10.2. Mixing them crashes (`free(): invalid pointer`).
- C++ SDK binaries: always run via `sdk2run ./bin/x` (inside g1_shell.sh) or `scripts/sdk2_run.sh`. It puts `/opt/unitree_robotics/lib` first for that process only.
- Never put the SDK libs (`/opt/unitree_robotics/lib`, `deps/unitree_sdk2/thirdparty`) on a global or shell-wide `LD_LIBRARY_PATH`; ROS nodes would load 0.10.2 instead of 0.10.5.
- Python: use `g1_shell.sh sim|real --py`. It sets `CYCLONEDDS_HOME` and puts `deps/cyclonedds/install/lib` first in that shell only.
- Rebuild the Python binding after any CycloneDDS change: `CYCLONEDDS_HOME=... pip install --force-reinstall --no-cache-dir --no-deps cyclonedds==0.10.2`.

## ROS 2 build (Phase 2)
    scripts/g1_shell.sh sim
    cd ~/erdem_g1_ws && colcon build --symlink-install --packages-up-to unitree_hg unitree_go unitree_api && colcon build --symlink-install
Packages: unitree_api, unitree_go, unitree_hg, unitree_ros2_example. The example executables are installed directly in `install/unitree_ros2_example/` (not `lib/`), so run them by path, not `ros2 run`.
No built target links libddsc from /opt/unitree_robotics; they use Jazzy's.

**ROS topic /X == DDS topic rt/X** (e.g. `/lowcmd` == `rt/lowcmd`, `/lowstate` == `rt/lowstate`). That is how the SDK and ROS 2 interoperate.
Message sizes: unitree_hg LowState.motor_state and LowCmd.motor_cmd are arrays of 35.

## Tests (loopback only, never the real interface)
- ROS only: one shell `ros2 topic pub -r 2 /lowstate unitree_hg/msg/LowState "{tick: 7, imu_state: {rpy: [0.1, 0.2, 0.3]}}"`, another shell `install/unitree_ros2_example/read_low_state_hg` -> prints the Euler angles.
- SDK -> ROS: `g1_shell.sh sim --py` -> `python -u scripts/tools/fake_lowstate.py 60` (fake robot, publishes rt/lowstate with a valid CRC);
  `g1_shell.sh sim` -> `scripts/sdk2_run.sh deps/unitree_sdk2/build/bin/g1_ankle_swing_example lo` (publishes rt/lowcmd, needs lowstate first);
  third `g1_shell.sh sim` -> `ros2 topic info -v /lowcmd`, `ros2 topic hz /lowcmd` (500 Hz), `ros2 topic echo /lowcmd --once`.
- ROS -> SDK: `ros2 topic pub /lowstate ...` plus `g1_shell.sh sim --py` -> `python -u scripts/tools/sub_lowstate.py 6`.

## Notes
- `config/cyclonedds_lo.xml` leaves multicast at default. `lo` is not multicast-capable and the SDKs disable multicast on it; forcing multicast on the ROS side made SDK participants invisible to ROS 2.
- Local libddsc 0.10.2 is built with `_FORTIFY_SOURCE` off: with Ubuntu's default hardening, creating a domain from a config containing `<Tracing><Verbosity>config</Verbosity>` aborts (`buffer overflow detected`). unitree_sdk2py adds that block whenever a network interface is passed (`ChannelFactoryInitialize(0, "lo")`), so this affects every Python example that takes an interface.
- `ros2 topic info -v` on SDK topics shows node `_CREATED_BY_BARE_DDS_APP_` and `Topic type hash: INVALID`. That is expected for non-ROS DDS participants.
- `scripts/g1_shell.sh` accepts `G1_CMD='...'` to run one command non-interactively.

## MuJoCo simulator (Phase 3)
Run: `scripts/run_sim.sh [--hands dex3|rubber]` (opens a clean sim shell, starts `unitree_mujoco` via sdk2_run; GUI opens on $DISPLAY; default `--hands dex3`, see Phase 3c). Extra args are passed through.
Build (clean env, ROS not sourced): `cd deps/unitree_mujoco/simulate && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make unitree_mujoco`.
Upstream's `jstest` target (joystick tool, unused here) fails to compile (missing `<cstdint>`); plain `make` exits 2 after unitree_mujoco is built, so build the `unitree_mujoco` target explicitly.
ldd: libddsc/libddscxx -> /opt/unitree_robotics/lib, libmujoco -> deps/mujoco (RUNPATH), libglfw -> system.

`simulate/config.yaml` diff vs `config.yaml.orig`: robot go2->g1, robot_scene scene.xml->scene_29dof.xml, domain_id 1->0, enable_elastic_band 0->1 (interface lo, use_joystick 0, idl_type -1 = unitree_hg for g1 were already set).

Keyboard (click the MuJoCo window first): `9` toggle elastic band (release/re-attach), `7` or `Up` shorten band (raise 0.1 m), `8` or `Down` lengthen band (lower 0.1 m), `Backspace` reset simulation. Band is attached to torso_link (stiffness 200, damping 100, anchor (0,0,3)).

Tests (each tool in its own `g1_shell.sh sim`; stop everything afterwards):
- a. `scripts/run_sim.sh`; then `ros2 topic hz /lowstate` (about 850 Hz), `ros2 topic echo /lowstate --once` (imu_state and motor_state populated). Topics seen: /lowstate /lowcmd /sportmodestate /secondary_imu /wirelesscontroller.
- b. `scripts/sdk2_run.sh deps/unitree_sdk2/build/bin/g1_ankle_swing_example lo`; `ros2 topic hz /lowcmd` (500 Hz); `python scripts/tools/watch_joints.py 6` in a `--py` shell prints ankle joint ranges (moves by ~0.3-0.6 rad).
- c. stop b, then `install/unitree_ros2_example/g1_low_level_example` (ROS 2); same watch_joints check.

## MoveIt 2: G1 29-DoF + Dex3 (Phase 3b-1 / 3b-2, mock hardware only; not connected to the simulator)
Model variants (source: unitree_ros `robots/g1_description`, commit 157ff950...; all in `src/g1_description/urdf`, selectable with `ros2 launch g1_description display.launch.py model:=<name>`):
- `g1_29dof_with_hand` (**default**): 29 body joints + 2x7 Dex3-1 joints = 43 movable joints; hand tip/base link `*_hand_palm_link`. Body joints are identical to `g1_29dof.urdf` and `scene_29dof.xml` (names, order, ranges, axes, origins).
- `g1_29dof`: no hands (`*_rubber_hand` tips); the earlier Phase 3b-1 model.
- Not used: `g1_29dof_with_hand_rev_1_0` (rev 1.0 hardware: hip-roll effort 139 vs 88 Nm, waist/shoulder origins ~1 cm different, mode_machine 5), `*_lock_waist_*`, Inspire hands, `g1_dual_arm`. If the real robot's geometry follows rev 1.0, switching is a copy of one URDF.
- Both URDFs: mesh paths rewritten to `package://g1_description/...`, and simple collision primitives added to `pelvis`, `waist_yaw_link`, `waist_roll_link` (no collision geometry upstream). See `NOTICE.md`.

Packages: `g1_description` (URDFs, 52 meshes, 34 MB, BSD-3 `LICENSE.unitree`), `g1_moveit_config` (Dex3 model only; mock hardware `mock_components/GenericSystem` for all 43 joints).

Run (RViz needs a display). First open a clean shell, then run the launch command in it:
    scripts/g1_shell.sh sim
    ros2 launch g1_description display.launch.py        # URDF + sliders + RViz   (model:=g1_29dof for the no-hand model)
    ros2 launch g1_moveit_config demo.launch.py         # MoveIt + mock controllers + RViz (use_rviz:=false for headless)
Headless test (demo running with use_rviz:=false): `python3 scripts/tools/g1_moveit_test.py` (IK per arm, collision negative control, plan+execute both_arms home->ready->home, pose goals, hands open->close->open, validity of arm x hand named-state combinations).

Planning groups (planning frame `world`, virtual joint fixed world->pelvis; waist and legs in no group):
- `left_arm` / `right_arm`: chain torso_link -> `left_hand_palm_link` / `right_hand_palm_link` (the palm link is the tip for IK and the end-effector parent). Joints `{left,right}_{shoulder_pitch,shoulder_roll,shoulder_yaw,elbow,wrist_roll,wrist_pitch,wrist_yaw}_joint`. `both_arms` = left_arm + right_arm (no IK solver; use joint/named-state goals).
- `left_hand` / `right_hand`: 7 joints each in Dex3 motor order 0..6: `{side}_hand_{thumb_0,thumb_1,thumb_2,middle_0,middle_1,index_0,index_1}_joint`. End effectors `left_hand_ee` / `right_hand_ee` (parent link = palm, parent group = arm).
- Named states: arms/both_arms `home` (arms down: shoulder_pitch 0, shoulder_roll +-0.2, elbow -1.0) and `ready` (elbow 0 = forearm horizontal in this URDF, shoulder_pitch -0.3, shoulder_roll +-0.15); hands `open` (all 0) and `close` (mid-range of the limits, as in Unitree's Dex3 "grip" example; left 0, 0.163, 0.873, -0.785, -0.873, -0.785, -0.873, right mirrored). All four arm x hand combinations are collision-free.
- Controllers (FollowJointTrajectory, `/<name>/follow_joint_trajectory`): `left_arm_controller`, `right_arm_controller`, `left_hand_controller`, `right_hand_controller` (+ `joint_state_broadcaster`). A later sim/real bridge must serve these action names.
- Limits: arms max_velocity 2.0 rad/s, max_acceleration 4.0 rad/s^2 (URDF has no acceleration limits); hands max_velocity 1.5 rad/s, max_acceleration 3.0 rad/s^2 (URDF: 12, thumb_0: 3 rad/s); default scaling 0.5. Position limits come from the URDF (thumb_1 URDF [-0.611, 1.047] left / [-1.047, 0.611] right is narrower than MJCF and the SDK example, which use +-0.724 / 0.742).
- Self-collision matrix: `collisions_updater` (Setup Assistant algorithm), 50,000 samples, `--default --always`: 54 links, 1431 pairs, 292 disabled = 49 adjacent + 241 never + 1 default (torso_link/waist_yaw_link) + 1 always (waist_support_link/waist_yaw_link); thumb-vs-finger/palm pairs stay checked. Command: `/opt/ros/jazzy/lib/moveit_setup_assistant/collisions_updater --urdf config/g1.urdf.xacro --srdf <srdf without matrix; robot name must be g1_29dof> --output config/g1.srdf --default --always --trials 50000 --min-collision-fraction 0.95`. Re-run after changing groups/URDF. **Four manual exceptions were added afterwards** (hand palm and wrist_yaw vs the hip_roll link of the same side, 296 disabled in total, marked with an XML comment in `g1.srdf`): the MuJoCo keyframe pose leaves the hands touching the hip links with 0.2-0.8 mm of overlap, which made every plan fail with START_STATE_IN_COLLISION; a negative robot padding did not fix it reliably. Re-add them after regenerating the matrix.

## Dex3 hand interface (findings, investigation only)
- DDS topics (ROS topic = DDS topic without `rt/`): command `rt/dex3/left/cmd` and `rt/dex3/right/cmd` (unitree_hg `HandCmd_`: `motor_cmd[7]` of `MotorCmd_` {mode, q, dq, tau, kp, kd}); state `rt/lf/dex3/left/state` and `rt/lf/dex3/right/state` (`HandState_`: `motor_state[7]`, `press_sensor_state[9]` with 12 pressures + 12 temperatures each, `imu_state`, power fields, `error[2]`). In ROS 2 these are `/dex3/{left,right}/cmd` and `/lf/dex3/{left,right}/state`.
- Motor order per hand = URDF joint order: 0 thumb_0, 1 thumb_1, 2 thumb_2, 3 middle_0, 4 middle_1, 5 index_0, 6 index_1. (The unitree_ros MJCF lists the right-hand actuators as index before middle: do not use MJCF actuator order as DDS order.)
- `mode` byte per motor: bits 0-3 motor id, bits 4-6 status (1 = enable), bit 7 timeout (1 = stop/release). Example gains: kp 0.5 / kd 0.1 (rotate), kp 1.5 / kd 0.1 (grip), 0/0 to release. No CRC in HandCmd. Joint limits in the examples (left/right): thumb_0 +-1.05, thumb_1 [-0.724, 1.05] / [-1.05, 0.742], thumb_2 [0, 1.75] / [-1.75, 0], middle/index_0 [-1.57, 0] / [0, 1.57], middle/index_1 [-1.75, 0] / [0, 1.75].
- unitree_mujoco (C++, upstream main = our commit 1eb6642): no Dex3 support. The bridge maps DDS motor i to MuJoCo actuator i for i < nu, writes the 35-entry hg arrays with that loop (nu = 43 with hands would overflow them), needs jointpos/jointvel/jointactuatorfrc sensor blocks of size nu, and has no `rt/dex3/*` topics. unitree_ros' hand MJCF (nu = 43) has only 4 sensors and a different actuator order. Options and effort estimate: see the Phase 3b-2 report.

## Arm/hand bridge to the simulator (Phase 3b-3): `src/g1_arm_bridge`
MoveIt pose goal -> G1 arms in MuJoCo (robot hung on the elastic band; legs and waist hold). Hands: real Dex3 commands, not simulated by unitree_mujoco.
Run (simulator first; never run another /lowcmd publisher at the same time, and do not reset the sim with Backspace while the bridge runs; restart the bridge after restarting the sim):
    scripts/run_sim.sh                       # terminal 1 (MuJoCo window, band attached)
    scripts/g1_shell.sh sim                  # terminal 2: open the shell first ...
    ros2 launch g1_moveit_config sim.launch.py   # ... then run this inside it (use_rviz:=false headless; arm_kp:=/arm_kd: arm gains; hand_state_source:=topic|command_echo)
`sim.launch.py` = robot_state_publisher + static world->pelvis TF + move_group (moveit_simple_controller_manager, no mock hardware) + RViz + `g1_arm_bridge`. Wall time.

Design (`g1_arm_bridge_node.cpp`, headers: `joint_map.hpp` names/indices, `trajectory.hpp` Hermite interpolation, `output.hpp` output backends):
- Body: subscribes `/lowstate`; 500 Hz `/lowcmd` for motors 0-28 (29-34 zero; mode 1 enable, mode_pr 0 = PR, mode_machine copied from lowstate, CRC from unitree_ros2's `motor_crc_hg` copied with attribution, `LICENSE.unitree_ros2`). Legs + waist hold the position captured from the first lowstate; arms follow the active trajectory (cubic Hermite on positions + velocities, dq as feed-forward) or hold the last target. Nothing is published before the first lowstate.
- Gains (unitree_ros2 `g1_low_level_example`, stage 1): kp 100 for motors 0-12, kp 50 for motors 13-28, kd 1.0 for all (waist roll/pitch and arms at kp 50). Parameters `body_kp`/`body_kd`; launch args `arm_kp`/`arm_kd`.
- `output_mode`: only `lowcmd` is implemented. Trajectory code only fills a `BodyCommand`; an `arm_sdk` backend (rt/arm_sdk) = one more `ArmOutput` subclass in `output.hpp`.
- Hands: `/dex3/{left,right}/cmd` (`unitree_hg/HandCmd`, 7 motors, DDS `rt/dex3/*/cmd`) at 100 Hz, mode byte `id | (1<<4)` (enable, timeout 0), kp 1.5 / kd 0.1 (`hand_kp`/`hand_kd`), q = active hand trajectory or last target (initial target: open = 0). Explicit joint -> Dex3 motor map, logged at startup and identical for both hands: 0 thumb_0, 1 thumb_1, 2 thumb_2, 3 middle_0, 4 middle_1, 5 index_0, 6 index_1 (the unitree_ros MJCF's right-hand actuator order, index before middle, is NOT used).
- `hand_state_source`: `command_echo` (default in sim: reported hand state = commanded q) or `topic` (`/lf/dex3/{left,right}/state`; a hand is not commanded until its state has been seen; initial target = its current q).
- `/joint_states` (100 Hz): 29 body joints from `/lowstate` + 14 hand joints from the chosen hand source, URDF names. Diagnostics: `/g1_arm_bridge/arm_tracking_error`, `leg_waist_deviation`, `last_goal_max_tracking_error` (Float64).
- Action servers (as in `moveit_controllers.yaml`): `/{left,right}_arm_controller/follow_joint_trajectory`, `/{left,right}_hand_controller/follow_joint_trajectory`.
- Safety: reject a trajectory whose first point is > 0.1 rad from the current state (`start_tolerance`), with joints of another controller, empty or malformed; targets clamped to the URDF limits; goal/path tolerances honoured (default goal tolerance `default_goal_tolerance` 0.03 rad (was 0.1 before gravity compensation: sag at kp 50 reaches ~0.06 rad and made MoveIt time out at 0.03); wait up to `default_goal_time_tolerance` 1.0 s for the arms to settle); cancel holds the current target; new goal preempts the old one; if `/lowstate` is older than 100 ms the bridge logs an error, pauses trajectories and keeps holding the last command (sim only; real-robot behaviour is decided in Phase 5).

Tests (scripts/tools): `g1_sim_monitor.py` (rates, drift, mode bytes, tracking), `g1_moveit_test.py` (the same MoveIt test as for mock hardware, now against the simulator), `g1_bridge_safety_test.py` (reject / cancel / clamp). Results (default gains): `/lowcmd` 500 Hz, `/dex3/*/cmd` 100 Hz with mode bytes 0x10..0x16, `/joint_states` 43 joints at 100 Hz, 12 s idle drift of all body joints 0.0001 rad; MoveIt test: all plans and executions succeed (both_arms home->ready->home, pose goals, hands open->close->open); arm tracking error up to 0.068 rad (gravity sag, not dynamics), final tip position error of the pose goals ~35 mm (with `arm_kp:=100` 0.038 rad and 19-22 mm), leg/waist deviation up to 0.045 rad (waist_pitch) during arm motion; Dex3 commands reach the `close` values.

Open item: decide `g1_29dof_with_hand` vs `g1_29dof_with_hand_rev_1_0` (hip-roll effort, waist/shoulder origins ~1 cm) from the real robot's `mode_machine` in Phase 5 (the sim reports mode_machine 5, which is the rev 1.0 value in the Unitree table).

## Gravity compensation (Phase 3b-4)
Model-based feed-forward torque instead of higher kp. `include/g1_arm_bridge/gravity_comp.hpp` (Pinocchio 4.1.0, `ros-jazzy-pinocchio`, already installed): the URDF is loaded with a fixed base at the pelvis (no free-flyer); every control cycle `tau_g = RNEA(q, 0, 0)` with q from `/lowstate` (hand joints use their commanded/echoed q; they are optional in the model) and gravity expressed in the pelvis frame from `lowstate.imu_state.quaternion` (w,x,y,z, body->world; fallback (0,0,-9.81) if the quaternion is invalid). `tau_g` is sent as `LowCmd.tau` on the waist (12-14) and arms (15-28) only; legs keep tau = 0. Each torque is clamped to +-0.5 x URDF effort (a warning is logged when it happens). Velocity terms are ignored (quasi-static).
Parameters (node defaults in brackets): `gravity_comp` [false; **true in sim.launch.py**], `gravity_comp_scale` [1.0, 0..1], `gravity_comp_waist` [true], `gravity_model_description` [empty = use `robot_description`]. Launch args: `gravity_comp`, `gravity_comp_scale`, `gravity_comp_waist`, `gravity_model`, `goal_tolerance` (default 0.03), `arm_kp`, `arm_kd`.
- **Model for the simulator:** unitree_mujoco's G1 (`g1_29dof.xml`) has NO hands, so `sim.launch.py` passes the no-hand URDF (`gravity_model:=g1_29dof`, default) to the compensator while MoveIt keeps the Dex3 model. With the Dex3 URDF the model torques were 1.7-3x too large (the hand masses are not in the sim). **On the real robot (Dex3 mounted) use `gravity_model:=robot_description`** (or `g1_29dof_with_hand`).
- **Sign/convention check:** the sim's own `tau_est` (MuJoCo `jointactuatorfrc`) reads ~0 and cannot be used. The torque the simulator applies is `tau + kp (q_cmd - q) + kd (dq_cmd - dq)`, which at rest equals the load; the bridge publishes model vs applied torque on `/g1_arm_bridge/gravity_check` (10 Hz, JointState: position = model tau_g, velocity = applied, effort = feed-forward) and `scripts/tools/g1_hold_test.py` compares them at the free-hanging `home` and `ready` poses. With the no-hand model all arm joints agree to 0.01 Nm (e.g. shoulder_pitch -2.45/-2.45, elbow -1.87/-1.87 Nm at `ready`), signs agree 100%. The startup log prints tau_g at the current pose and warns if an arm joint exceeds 10 Nm; the sim's keyframe pose rests the hands on the hips, so do not use the startup values as a check.
- **Waist caveat:** the model assumes the pelvis is the support. The sim robot hangs from the torso band, so the waist torque the sim needs is 0.24-0.34 x the model value (waist_pitch, home/ready: model -6.1/-11.4 Nm vs applied -1.4/-3.9 Nm). Waist compensation still gave the best tip accuracy (it cancels the change of the waist tilt between poses) but leaves a constant offset of about -0.06 rad; `gravity_comp_waist:=false` leaves arms equally good but tip errors ~13 mm. Re-check on the real robot (standing / gantry).

Results (sim, band attached, same MoveIt goals as before; hold = 10 s at `home` / `ready`; tests = `g1_moveit_test.py`, 10 executions; waist offset = mean waist_pitch minus the bridge hold reference, home/ready):

| # | Config | Arm hold error max, home / ready [rad] | Executions failed | Tip error L / R [mm] | Max arm tracking error [rad] | Max leg/waist deviation [rad] | waist_pitch offset home / ready [rad] |
|---|---|---|---|---|---|---|---|
| 1 | comp off, tol 0.1 (Phase 3b-3) | 0.0267 / 0.0482 | 0/10 | 34.4 / 31.0 | 0.0615 | 0.083 | +0.029 / +0.077 |
| 2 | comp off, tol 0.03 | 0.0259 / 0.0551 | 3/10 (TIMED_OUT) | 37.7 / 36.7 | 0.0703 | 0.066 | +0.021 / +0.059 |
| 3 | **comp on** (waist incl.), kp 50, tol 0.03 | 0.0010 / 0.0010 | 0/10 | **4.7 / 2.6** | **0.0065** | 0.074 | -0.057 / -0.074 |
| 4 | comp on, waist excluded | 0.0010 / 0.0008 | 0/10 | 13.7 / 12.4 | 0.0066 | 0.087 | +0.032 / +0.086 |
| 5 | comp on, **arm_kp 30** | 0.0010 / 0.0010 | 0/10 | 5.9 / 4.3 | 0.0103 | 0.071 | -0.054 / -0.071 |

Defaults chosen: `gravity_comp` true, scale 1.0, waist included, gravity model = no-hand URDF in sim, goal tolerance 0.03 rad, start tolerance 0.1 rad, arm kp 50 / kd 1.0 (kp 30 also works). Tooling: `scripts/tools/g1_hold_test.py`.

## Ground start and simulated Dex3 hands (Phase 3c) - local patch to unitree_mujoco
All changes to `deps/unitree_mujoco` are in `deps/unitree_mujoco.local.patch` (`git diff --binary`, 9.4 MB because of the hand meshes; applies cleanly to commit 1eb6642: `cd deps/unitree_mujoco && git apply ../unitree_mujoco.local.patch`). It also contains the earlier config.yaml edits (robot g1, scene, domain 0, band on). Every new behaviour is gated by an optional key in `simulate/config.yaml`; with the keys absent the simulator behaves as upstream. Files: `simulate/config.yaml` (+14 lines of keys), `simulate/src/param.h` (+13), `simulate/src/main.cc` (+82), `simulate/src/unitree_sdk2_bridge.h` (+4), new `simulate/src/dex3_bridge.h` (151), new `unitree_robots/g1/{g1_29dof_dex3.xml,scene_29dof_dex3.xml}` + 16 meshes `meshes/dex3_*_hand_*_link.STL` (prefixed because upstream already ships different `*_hand_*.STL` files that must not be overwritten). Generator for the MJCF: `scripts/tools/make_g1_dex3_mjcf.py`.

New config keys (all optional): `initial_base_height` [m] (z of the floating base at start / after Backspace; 0.793 = feet exactly on the floor), `elastic_band_initial_length` [m] (band rest length at start, default 0), `log_foot_forces` (1: print band force, floor contact force and, with Dex3, finger-link contacts every 2 s), `enable_dex3` (1: model has the 14 hand actuators after the 29 body ones; body loops limited to 29 motors, Dex3 handled by `Dex3Bridge`). CLI override: `-d 0|1` (`--dex3`). `scripts/run_sim.sh --hands rubber` = `-s scene_29dof.xml -d 0` (original scene, hands not simulated); the default `--hands dex3` uses config.yaml (`scene_29dof_dex3.xml`, `enable_dex3: 1`).
- **Ground start values:** `initial_base_height: 0.793`, `elastic_band_initial_length: 0.743`. Total weight 344.5 N (rubber scene) / 354.8 N (Dex3). Measured in the simulator after 3 s: base z 0.791, band 293.2 N = 85% (83% with Dex3), feet 51.2 N (15%; 61.5 N with Dex3), 8 sphere contacts, L/R 25.5/25.7 N; unchanged over 35 s with the bridge holding the legs. Band: stiffness 200, damping 100, anchor (0,0,3) as before; keys 7/8/9 unchanged (7 shortens = lifts, 8 lengthens = lowers, 9 releases).
- **Hybrid model** `g1_29dof_dex3.xml`: body, actuators 0-28, joints and the 95 sensors identical to `g1_29dof.xml`; the rubber hand is replaced by the Dex3 hand from unitree_ros `g1_29dof_with_hand.xml` (wrist_yaw_link inertial includes the palm: 0.4574 kg = URDF wrist 0.0846 + palm 0.3728; 14 finger bodies). Appended: motors 29-35 (left) and 36-42 (right) in Dex3 order (force limit = joint actuatorfrcrange: 2.45 Nm thumb_0, 1.4 Nm others) and 42 sensors (jointpos/jointvel/jointactuatorfrc) after the existing ones. Finger links match the Dex3 URDF used by MoveIt to 3e-5 (mass, COM, principal inertia); total 36.165 kg vs 36.168 kg. Joint limits match except `thumb_1`: MuJoCo/Unitree [-0.724, 1.047] (right [-1.047, 0.724]) vs URDF [-0.611, 1.047] (right [-1.047, 0.611]); MoveIt uses the narrower URDF range. Simulation choice (not Unitree data): hand joints get armature 0.001, damping 0.02, frictionloss 0.01, because the bridge applies PD torques explicitly at 1 kHz and finger inertia is ~1e-5 kg m^2.
- **Dex3 in the simulator:** subscribes `rt/dex3/{left,right}/cmd`; motor k = `motor_cmd[k]` (Dex3 order); `tau = tau_ff + kp (q_des - q) + kd (dq_des - dq)` only if the mode byte has status (bits 4-6) = 1 and timeout (bit 7) = 0, else 0; clamped to the actuator force range; publishes `rt/lf/dex3/{left,right}/state` at 200 Hz (motor_state q, dq, tau_est = applied torque; pressure/IMU zero). No command received = zero torque (limp hands).
- **`sim.launch.py sim_hands:=dex3|rubber`** (default dex3): dex3 -> `hand_state_source:=topic` and the gravity model = Dex3 URDF (`robot_description`); rubber -> `command_echo` and the no-hand gravity model, as in Phase 3b-4. Both can be overridden (`hand_state_source`, `gravity_model`). The bridge now publishes `/joint_states` clamped to the URDF limits (a joint pressed against its stop reads microradians beyond it, which made MoveIt reject the start state).
- Practical note: start the bridge soon after the simulator. Until the first `/lowcmd` the arms are limp and fall onto the hips (elbow ~1.4 rad); MoveIt handles that pose (palm/wrist/thumb contact exceptions), but first move the arms to `ready` before closing the hands (closed fingers collide with the hip links).

Results (Dex3 scene, robot on the ground, band attached; `scripts/tools/g1_dex3_test.py`, `g1_hold_test.py`, `g1_moveit_test.py`):
- a. State 200 Hz, command 100 Hz; open<->close on both hands: max |state - command| during the motion 0.068-0.074 rad (lag at ~0.5 rad/s), settles within 0.02 rad in <= 0.033 s after the command stops, final error vs named state 0.005-0.008 rad (joint friction). Finger contacts logged at every simulation step: only each thumb_1 against its own wrist/palm geom (0.1 mm, present when open) and hand-vs-hip when the arms rest on the hips; no finger-on-finger contact.
- b. Gravity check with the Dex3 model, model vs applied torque (home / ready): shoulder_pitch -2.23/-2.23 and -4.97/-4.97 Nm, elbow -2.03/-2.03 and -3.31/-3.31, wrist_pitch -0.67/-0.67 and -1.17/-1.17, all arm joints agree, sign 11/11; steady-state arm error <= 0.001 rad. Waist (model vs applied): waist_pitch -6.1/-3.7 and -12.5/-8.9 Nm (the same torso-hang caveat as in 3b-4, closer than without hands).
- c. `g1_moveit_test.py` all pass (hand close accepted within 0.02 rad; the simulated hand stays ~0.011 rad off the named state). Dex3 vs rubber vs the 3b-4 table (rubber hands on a hanging robot):

| Config | Tip error L / R [mm] | Max arm tracking error [rad] | Max leg/waist deviation [rad] | Notes |
|---|---|---|---|---|
| 3b-4 row 3 (hanging, rubber) | 4.7 / 2.6 | 0.0065 | 0.074 | |
| rubber on the ground (regression) | 4.6 / 5.7 | 0.0065 | 0.040 | all pass |
| **Dex3 on the ground** | **3.7 / 4.4** | 0.0088 | 0.072 | all pass; hand goals track within 0.049 rad (lag) |

## Real robot (Orin) - read-only observer (Phase 5a)
Shared lab G1 EDU 29-DoF + Dex3. **Nothing in this phase may publish `/lowcmd`, `/arm_sdk`, `/dex3/*/cmd` or `/api/*`.** The bridge runs on the Orin only with `output_mode:=none`.
- Orin: aarch64, Ubuntu 20.04 / JetPack 5 (ROS 2 Foxy on the host, other people's environments - never use them), Docker 24 (lab-approved, needs sudo), `eth0` 192.168.123.164 (robot), `wlan0` 192.168.1.164 (lab Wi-Fi). The laptop reaches it only over Wi-Fi (`wlp0s20f3`, 192.168.1.x). Only `~/erdem_g1_ws` on the Orin is ours.
- **Bridge `output_mode`**: `lowcmd` (sim; `/lowcmd` + `/dex3/*/cmd`), `arm_sdk` (not implemented), `none` (observer: `/lowstate` + Dex3 state -> `/joint_states` only; no command publishers and no action servers, so MoveIt cannot execute against it). Guard topics per mode: lowcmd -> `/lowcmd` + `/dex3/*/cmd`; arm_sdk -> `/arm_sdk` + `/dex3/*/cmd` (the onboard controller publishes `/lowcmd`, so it is not checked); none -> no guard, the bridge logs foreign publishers on all four command topics once at startup. Guard check interval 0.1 s. `hand_state_source:=topic` reads `/dex3/{left,right}/state` (`hand_state_topic_left/right`; sim.launch.py passes the simulator's `/lf/dex3/*/state`); `/joint_states` is not published until both hand states have arrived (a warning says what is missing).
- **DDS on the Orin: eth0 only, never wlan0 / multi-homed.** Measured on the robot: with `eth0` + `wlan0` in one participant `/lowstate` arrived at ~19 Hz with 2.4 s gaps and `/dex3/left/state` not at all; with `eth0` only (what the robot's own `~/cyclonedds_ws/cyclonedds.xml` does, `AllowMulticast spdp`) `/lowstate` is ~1042 Hz and `/dex3/left/state` ~831 Hz. `config/cyclonedds_orin.xml` is now exactly that. `/arm_sdk` on the robot has one idle bare-DDS RELIABLE publisher endpoint (sends nothing) plus the robot's BEST_EFFORT subscriber.
- **Laptop link = zenoh-bridge-ros2dds 1.10.2** (not DDS over Wi-Fi). Laptop: `scripts/g1_shell.sh wifi` (DDS on `lo` only, domain 0; `config/cyclonedds_wifi.xml`) + `scripts/run_zenoh_laptop.sh` (client, PID-managed, log `.run/zenoh.log`; shown by `g1_status.sh` with its sockets and a warning if it ever connects to 192.168.1.110). Orin (inside the container): `docker/run_zenoh_orin.sh` (router listening on `tcp/192.168.1.164:7447` only). Configs `config/zenoh_orin.json5` / `config/zenoh_laptop.json5`: multicast scouting and gossip off on both sides, only explicit endpoints (the lab Wi-Fi's Jackal zenoh router 192.168.1.110:7447 is never contacted). **Strict allow-list** (the bridge forbids `allow` + `deny` together, so everything not listed is denied by omission): Orin -> laptop publishers `/joint_states`, `/g1_arm_bridge/diagnostics`; action servers `/{left,right}_{arm,hand}_controller/follow_joint_trajectory`; services `/g1_arm_bridge/engage`, `/g1_arm_bridge/release` (the last three are allow-listed ahead of time: the bridge has no diagnostics topic and no engage/release services yet, and in `output_mode none` it has no action servers). Never routed: `/lowstate`, `/lowcmd`, `/arm_sdk`, `/arm_sdk_dryrun`, `/dex3/*`, `/lf/*`, `/api/*`. Binaries: x86_64 in `deps/zenoh/bin1.10.2` (not tracked; URL + sha256 in `deps.repos` and Fresh setup), arm64 fetched on the laptop into `docker/vendor/` (gitignored, see `docker/vendor/README.md`; the Orin's build containers cannot reach github.com:443) and sha256-verified again by `docker/Dockerfile.orin` (runs on the Orin, verified 2026-12-07). The laptop and the simulator both use `lo` + domain 0: do not run `g1_shell.sh sim` and `wifi` stacks at the same time. Never subscribe to `/lowstate` or `/lowcmd` from the laptop.
- **Local zenoh test** (laptop only, `run_zenoh_laptop.sh --test-orin` / `--test-laptop`, stacks with `run_bridge_stack.sh --name/--domain`, `start_bridge:=false|start_moveit:=false`): simulator + bridge + a router-mode bridge on domain 0 ("Orin"), MoveIt + a client-mode bridge on domain 7 ("laptop"), same configs and allow-lists, endpoints overridden to 127.0.0.1:7447. `g1_moveit_test.py` ALL PASS through zenoh (tip errors 2.3 / 2.3 mm, hands included); `g1_zenoh_denial_test.py` ALL PASS: only `/joint_states` (91 Hz in that loaded test) plus MoveIt's own topics are visible in domain 7, no `/lowstate`, `/lowcmd`, `/arm_sdk`, `/dex3/*`, `/lf/*`; endpoints (never messages) created in domain 7 on every denied topic changed nothing in domain 0, and `/lowcmd` there keeps only `g1_arm_bridge`. Sockets: the router bridge listens only on 127.0.0.1:7447, the client has one connection to it, no multicast scouting socket.
- **Docker** (`docker/`, run on the Orin with sudo): `build.sh` (image `erdem_g1:jazzy`, arm64 `ros:jazzy-ros-base` + cyclonedds RMW, dds-idl generator, pinocchio, control_msgs, robot_state_publisher, xacro, colcon, vcstool; no MoveIt), `run.sh` (detached `erdem_g1`, `--net=host`, `--restart no`, `--cap-drop=ALL`, workspace at `/ws`, uid/gid 1000), `exec.sh` (shell with `env_robot.sh`: Jazzy + `/ws/install`, RMW cyclonedds, `cyclonedds_orin.xml`, domain 0, prompt `[g1-orin]`), `stop.sh`; inside: `/ws/docker/build_ws.sh` (imports only unitree_ros2 from `docker/deps_orin.repos`, builds g1_arm_bridge + g1_description).
- **Deploy** from the laptop: `scripts/deploy_orin.sh` (dry run, shows the list) then `scripts/deploy_orin.sh --go`: rsync of `git ls-files` plus `docker/vendor/*.zip`, over the SSH master socket, into `~/erdem_g1_ws`, never `--delete`.
- Sim tests of this phase: `scripts/tools/g1_none_mode_test.py` (output_mode none: `/joint_states` 100 Hz, 43 joints, no command topic, no action server), `g1_guard_test.py` and `g1_moveit_test.py` re-run in lowcmd mode: all pass (guard reaction 0.07 s after the foreign publisher, publisher removed after 0.32 s).

### Zenoh authentication (mandatory for the robot link)
usrpwd on both bridges. Secret: `.secrets/zenoh_auth` on the laptop (gitignored, 600), one line `user:password`; create once with `mkdir -m 700 -p .secrets && (umask 077; printf 'g1laptop:%s\n' "$(openssl rand -hex 24)" > .secrets/zenoh_auth)`. `deploy_orin.sh` sends it as an explicit extra file. The run scripts build the effective config at start (`scripts/lib/zenoh_auth.sh`) and keep the config dump out of the log (it would contain the password). usrpwd authenticates clients; it does **not** encrypt the link (TLS would). Never start `zenoh-bridge-ros2dds` on the robot with the plain `config/zenoh_orin.json5`.

### Runbook: live view of the real robot (verified 2026-12-07)
Read-only. Run in this order.

**Deploy** (laptop; SSH master socket `~/.ssh/g1-orin.sock` open): `scripts/deploy_orin.sh`, check the list, then `scripts/deploy_orin.sh --go`.

**Orin, terminal 1** (host):

    cd ~/erdem_g1_ws
    sudo ./docker/build.sh                              # only if docker/Dockerfile.orin or docker/vendor/ changed
    sudo ./docker/run.sh                                # starts the existing container, creates it if absent (after build.sh: sudo ./docker/stop.sh --rm first)
    sudo ./docker/exec.sh /ws/docker/build_ws.sh        # only after source changes or an image rebuild
    sudo ./docker/exec.sh
    # inside the container:
    timeout 5 ros2 topic hz /lowstate                   # ~1042 Hz
    timeout 5 ros2 topic hz /dex3/left/state            # ~840 Hz (right ~825 Hz)
    for t in /lowcmd /arm_sdk /dex3/left/cmd /dex3/right/cmd; do echo "=== $t"; ros2 topic info -v $t --no-daemon --spin-time 3 | grep -E "count|Node name"; done
                                                        # publishers: 2, 1 (idle), 0, 0 - all Unitree's
    /ws/docker/run_bridge_observer.sh                   # output_mode=none; leave running

**Orin, terminal 2**: `cd ~/erdem_g1_ws && sudo ./docker/exec.sh`, then `/ws/docker/run_zenoh_orin.sh` (listens on `tcp/192.168.1.164:7447` only; the only route is `/joint_states`).

**Laptop** (no simulator running):

    scripts/run_zenoh_laptop.sh                         # terminal A; opens the wifi shell itself
    scripts/g1_status.sh                                # one connection, to 192.168.1.164:7447
    scripts/g1_shell.sh wifi                            # terminal B, then inside it:
    ros2 topic list                                     # /joint_states, /parameter_events, /rosout - no /lowstate
    ros2 topic hz /joint_states                         # ~100 Hz
    ros2 launch g1_description display.launch.py joint_state_publisher:=false

**Stop**: laptop: Ctrl-C in RViz's terminal, `scripts/g1_stop_all.sh`. Orin: Ctrl-C in both container terminals, `exit`, then `sudo ./docker/stop.sh` (stops only; `--rm` also removes it).

## Phase 5c: command paths (validated in sim; nothing has moved the real robot)
Two ways to command the arms, both with `engage` / `release` services, 50 Hz `/g1_arm_bridge/diagnostics`, 0.5 rad/s cap (a faster trajectory is slowed as a whole), URDF clamp, first-point tolerance 0.05 rad, hands disabled, gravity compensation off, `dry_run` variants.

**Path B (first, 5d): `lowcmd`, real profile** - robot SUSPENDED, in debug mode, onboard controller off. `docker/run_bridge_lowcmd.sh dry|live`. All 29 body motors; legs + waist hold the pose captured at engage; gains of unitree_sdk2 `g1_ankle_swing_example.cpp` l.67-82 (ramped 0->1 over 3 s). Release / Ctrl-C: the **safe return** (below), then kp ramps to 0 over 3 s, then damping (kp 0, tau 0, kd 8 on the arms, 1 on legs and waist) for 1 s. Stale `/lowstate` (50 ms), foreign `/lowcmd`, second Ctrl-C: damping at once. **Link-loss watchdog** (both paths): `engage` needs `/g1_arm_bridge/heartbeat` (10 Hz, started by `real.launch.py`); none for 1 s while ACTIVE aborts the trajectory (the joints that were moving hold their measured pose, an arm without a trajectory keeps its command) until the heartbeat is back and `engage` is called again. Orin-local stop: `docker/release_bridge.sh` (returns, then damps). Live start needs `/lowcmd` SILENT for >= 1.5 s (message flow, as the lab's code does; idle publisher endpoints are ignored) and any foreign message later means damping + exit; `mode_machine` is copied from `/lowstate`. `lowcmd_profile` now defaults to `real`; `sim.launch.py` passes `sim` (old behaviour).

**Path A (later): `arm_sdk`** - Unitree motion-control mode, standing. `docker/run_bridge_armsdk.sh dry|live`. Motors 12-28, weight in `motor_cmd[29].q`, kp 60 / kd 1.5, CRC (`g1_arm7_sdk_dds_example`). Release: return to engage pose, weight to 0 over 2 s; faults: hold, 3 s. Sim: `run_sim.sh -a 1` emulates the onboard controller. Command mix and required mode: unitreerobotics/xr_teleoperate wiki "Motion".

**Debug mode** (facts supplied by the user from Unitree's G1 docs, support.unitree.com G1_developer quick_start / remote_control; those pages could not be fetched by the agent): L2+R2 while suspended and in damping or zero torque halts motion control; L2+A moves to a diagnostic position, L2+B returns to damping; LED solid yellow = debug, solid purple = zero torque; no balance. From code (lab "developer mode"): `scripts/tools/g1_motion_switcher.py check|release --robot-supported|restore` - by hand only, y/N, and the **only** component allowed to publish `/api/*`. Service `motion_switcher`, CheckMode 1001 / SelectMode 1002 / ReleaseMode 1003 (unitree_sdk2 `include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp` l.15, l.25-27); ROS topics `/api/motion_switcher/{request,response}` (unitree_ros2 `g1_motion_switch_client.hpp` l.33). Community docs (via the user): motors HOLD the last low-level command.

**Laptop**: in `scripts/g1_shell.sh wifi`: `ros2 launch g1_moveit_config real.launch.py` (RViz + move_group + authenticated zenoh; arm controllers only; planning limited to 0.5 rad/s; contacts inside a hand ignored). Dry-run driver: `scripts/tools/g1_dryrun_goals.py`. Recorder (Orin): `scripts/tools/g1_armsdk_record.py --topic /lowcmd_dryrun`. First motion: `scripts/tools/g1_single_joint_move.py` (`--stay` to roll a shoulder out if MoveIt reports a hand-hip start collision).

**Sim tests**: `run_sim.sh` + `scripts/tools/g1_link_test.py` (watchdog, local stop, killed / frozen zenoh); `scripts/tools/g1_zenoh_dryrun_test.sh` from a normal terminal (dry run over authenticated zenoh); `run_sim.sh` + `scripts/tools/g1_lowcmd_test.py`; `run_sim.sh -a 1` + `scripts/tools/g1_armsdk_test.py` (both inside `g1_shell.sh sim`).

## Remote e-stop and one-command session
**Remote e-stop (in `g1_arm_bridge`).** In debug mode the remote's own L2+B does **nothing** while our `/lowcmd` stream runs (verified on the real robot 2026-12-11). The bridge therefore reads the remote itself from `/lowstate.wireless_remote` (layout: unitree_sdk2 `example/g1/low_level/gamepad.hpp` l.35-38, bit order l.14-29: byte 2 bit 5 = L2, byte 3 bit 1 = B). L2+B on 2 consecutive samples: damping at once (kp 0, tau 0, kd 8 arms / 1 legs and waist) for 1 s, state `STOPPED`, goals aborted, `engage` / `release` refused, nothing published until the bridge is restarted (`g1_down.sh`, `g1_up.sh`). Every output mode (arm_sdk: if not engaged it only latches). **It only works while the bridge runs and the remote data reaches `/lowstate`**: check first with `g1_remote_monitor.py`; diagnostics `remote_data` false = it cannot see the remote. The bit layout is confirmed on real data: the recording `bags/2026-12-07_idle_handmove` holds a real L2+B press (bytes `55 51 20 02`), and `g1_replay_test.py` checks that it stops the bridge. The e-stop has not yet been run on the real robot. Test: `scripts/tools/g1_estop_test.py` (fake robot, no simulator).

**Orin** (host, `~/erdem_g1_ws`, one sudo each):

| Command | Does |
|---|---|
| `sudo ./docker/g1_tool.sh mode check` / `mode release --robot-supported` | motion switcher (y/N) |
| `sudo ./docker/g1_tool.sh remote` | read-only remote button monitor |
| `sudo ./docker/g1_tool.sh gravity` | read-only: model vs measured gravity torque |
| `sudo ./docker/g1_up.sh dry\|live` | starts container, zenoh and recorder (detached, `logs/`), checks `/lowcmd` silence (live), bridge in the foreground; refuses if already running |
| `sudo ./docker/g1_status.sh` | mode, `/lowcmd` rate, processes, bridge state, heartbeat, gravity scale, zenoh peers, last log lines |
| `sudo ./docker/g1_down.sh` | bridge (normal release path: asks first unless it is IDLE or STOPPED), recorder, zenoh; never SIGKILLs the bridge |

**Laptop**: `scripts/g1_laptop_up.sh` starts `real.launch.py` (log in `logs/`) and leaves one control shell: `g1_engage`, `g1_release`, `g1_diag`, `g1_pose`, `g1_joint`, `g1_gscale <x>`, `g1_mode <cmd>` (over the SSH master socket), `g1_help`. Leaving it stops the launch (an engaged bridge then holds, LINK_LOST). `g1_gscale` needs `/g1_arm_bridge/set_parameters` through zenoh, now on the allow-list: an authenticated laptop can call it. The bridge has a **whitelist**: only `gravity_comp_scale` [0, 1], `default_goal_tolerance` [0.03, 0.2] and `tracking_error_limit` [0.1, 0.3] (it cannot be switched off at runtime), never during a trajectory; everything else is rejected and logged.

## Operator sheet: move one arm's palm to a pose (real robot, path B)
Prerequisite: the lab-day steps in HANDOFF.md up to and including the e-stop check. One person on the remote and the power switch, one typing. **Always look at the plan before executing.** Rehearsed in sim only.

**Start**: Orin: `run_zenoh_orin.sh`, `run_bridge_lowcmd.sh live`. Laptop (`scripts/g1_shell.sh wifi`): `ros2 launch g1_moveit_config real.launch.py` (zenoh, heartbeat, RViz with `left_arm`, scaling 0.1), then `ros2 service call /g1_arm_bridge/engage std_srvs/srv/Trigger`. Engaging must not move the robot. Further commands below also run in a `g1_shell.sh wifi` shell.

**1. Shoulders out.** At the real resting pose the hands touch the hips, and the left shoulder yaw rests near -111 deg: turning it back needs much more room than just clearing the hip. From that pose (fake robot, 2026-12-11): **left +40 deg** (measured roll about 48 deg; at +30 deg `--ready` is still refused) and **right -20 deg** (about -27 deg):

    g1_joint --joint left_shoulder_roll_joint --deg 10 --stay     # 4 times
    g1_joint --joint right_shoulder_roll_joint --deg -10 --stay   # 2 times

Each step starts from the **measured** angle, so with sag (gravity compensation off) it gains less than 10 deg: repeat until the printed measured angle is reached.

**2. Working posture.** From a hanging, straight arm a 5 cm palm move needs about 1 rad at the elbow. Repeat for each arm until it says "nothing to do" (fake robot: 7 steps left, 5 right):

    python3 scripts/tools/g1_pose_goal.py --arm left --ready

**3a. By command line**

    python3 scripts/tools/g1_pose_goal.py --arm left  --dxyz 0 0 5                  # cm; pelvis axes: x forward, y left, z up
    python3 scripts/tools/g1_pose_goal.py --arm right --drpy 0 10 0                 # deg, about pelvis axes; position unchanged
    python3 scripts/tools/g1_pose_goal.py --arm left  --xyz 0.25 0.28 0.15          # metres, absolute; orientation kept unless --rpy (deg)
    python3 scripts/tools/g1_pose_goal.py --arm right --dxyz 5 0 0 --repeat-back    # then plan the return to the starting joints, ask again

It prints current and goal pose, the change of each joint, duration and clearance, then asks y/N. `--plan-only` never moves. Check: joint changes small, only the requested arm listed. From the working posture 5 cm was accepted in +-x, +-y and +z; **-z was rejected** (elbow near straight).

**3b. By RViz**: Planning tab, Planning Group = the arm, Start State `<current>`; drag the marker; **Plan**; watch the whole animation (only that arm; no large elbow or shoulder swing; hand stays away from the body); then **Execute**. **Never use Plan & Execute.** Velocity / acceleration scaling stay at 0.10. **RViz enforces none of the limits below** (MoveIt collision checking only, and hand-against-hip_roll is not checked), so use small marker moves or use the tool.

**Limits of `g1_pose_goal.py`** (override only with `--unsafe-limits`)

| Limit | Value |
|---|---|
| Palm move from the current pose (also for absolute goals) | 10 cm, 20 deg |
| Any joint, anywhere along the plan | 0.5 rad |
| Hand (palm and fingers) to torso / pelvis / waist / head / legs | 5 cm at the goal; the path may not come closer than that (or than it already is) |

The bridge always applies, whatever sends the goal: 0.5 rad/s cap, URDF joint limits, first point within 0.05 rad. At scaling 0.1 motions run at about 0.05 rad/s (5 cm takes 7-20 s).

**Gravity compensation and accuracy.** The bridge starts with it OFF (`gravity_comp_scale` 0.0): the arm sags about 0.06 rad and again at the start of each motion (sim: 35-49 mm miss; in one "5 cm forward" test the palm moved +1.9 cm forward, +1.3 cm left and 3.5 cm DOWN, and an absolute goal asking about +2 cm in z ended at -1.2 cm). At scale 1.0, arms only, the miss was 1.0-4.5 mm and 0.4-1.1 deg in sim. It acts on the ARM joints only (the robot hangs by the torso, so the pelvis-fixed model is wrong for the waist). **Staged on the real robot; never run there yet.** Order: single-joint moves with it off; then, holding still, with the shoulders out (on the Orin host `sudo ./docker/g1_tool.sh gravity`, on the laptop `g1_gscale <x>`; the commands below are the same thing inside the container):

    python3 /ws/scripts/tools/g1_gravity_check_real.py            # model tau_g vs measured tau_est per arm joint, at the current scale
    ros2 param set /g1_arm_bridge gravity_comp_scale 0.5          # ramped over 2 s; refused while a trajectory runs; write 1.0, not 1
    python3 /ws/scripts/tools/g1_gravity_check_real.py            # only if CONSISTENT: 1.0, and check again. Otherwise 0.0

With 1.0 consistent, also tighten the success check: `ros2 param set /g1_arm_bridge default_goal_tolerance 0.05` (0.15 on the real profile because of sag with compensation off). Pose goals (steps 1-3) only after that.

**Safe release** (`release`, one Ctrl-C, `g1_down.sh`, `release_bridge.sh`, also after LINK_LOST / TRACKING_ABORT). It never drives straight back to the engage pose (that took both hands into the hips from `--ready`). Order: (1) shoulder rolls **out** to `return_shoulder_roll` 0.85 rad (48 deg), or stay if already further; (2) elbows and wrists to the engage pose; (3) shoulder yaw; (4) shoulder pitch; (5) a roll that was further out comes in to 48 deg. Then kp ramps to 0 over 3 s and the arms sink on kd 8. The rolls are **not** brought in under power; where the arms come to rest is up to gravity (they may end resting on the hips). An arm whose other joints are within 0.1 rad of the engage pose does not move. **UNFINISHED, see HANDOFF "In progress":** only partly checked offline (`scripts/tools/g1_return_geometry.py`); the bridge itself has not been run with this return (`g1_return_test.py` never run); never run on the real robot. It is not a collision-aware planner: exotic poses (arm overhead or behind the back) come closer to the body, and obstacles or the other arm are not considered.

**How to abort**
- Stop this motion, keep holding: **Ctrl-C** in the `g1_pose_goal.py` terminal (tested), or RViz **Stop** (not tested).
- Safe release, then damp: `ros2 service call /g1_arm_bridge/release std_srvs/srv/Trigger`, or on the Orin `/ws/docker/release_bridge.sh`.
- Damp at once: **L2+B** on the remote (the bridge's own e-stop), **Ctrl-C twice** in the bridge terminal on the Orin, or the power switch.
- Arm blocked or pushed: more than 0.25 rad from its command for 0.2 s, the bridge reports TRACKING_ABORT, aborts, holds the measured pose and rejects goals until `engage` or `release`.
- Link or laptop lost: after 1 s the moving arm stops at its measured pose, the other keeps its command; both stay powered and stiff. Check the robot, then `engage` or `release`.
