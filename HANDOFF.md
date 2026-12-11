# HANDOFF - Phase 5c Part A done on wip/5c-armsdk (2026-12-11)

Live read-only view of the real G1 on the laptop works: Orin observer bridge -> zenoh -> laptop RViz. Commands: README, "Runbook: live view of the real robot".

## Verified on the real robot (2026-12-07, zero-torque, on the gantry)
- Orin DDS eth0-only: `/lowstate` 1042 Hz, `/dex3/left/state` ~842 Hz, right ~826 Hz, `mode_machine` 5.
- Command publishers unchanged with the observer running: `/lowcmd` 2, `/arm_sdk` 1 (idle), `/dex3/*/cmd` 0 (all Unitree's).
- `/joint_states`: 43 joints, 100 Hz on the Orin, 99.97 Hz on the laptop over Wi-Fi (longest gap 54 ms; ping avg 45 ms, max 103 ms in the same minute).
- Zenoh: one connection laptop <-> 192.168.1.164:7447, nothing to 192.168.1.110, `/lowstate` not visible on the laptop.
- Pose in RViz matches the robot; arm moved by hand followed on the same side and in the same direction (user check).
- `left_hand_index_0_joint` raw -1.5741 vs URDF limit -1.5708 (0.0033 rad): clamped and logged. The bridge warns from 0.01 rad.

## State left behind
- Orin `~/erdem_g1_ws`: deployed from 52ebd55 (later commits are docs only, see `.deployed_commit`). Image `erdem_g1:jazzy` includes the zenoh bridge; workspace built. Build containers there cannot reach github.com:443, hence `docker/vendor/` (do not change the Orin's Docker networking).

## Phase 5c (branch wip/5c-armsdk): Part A done, Part B (real dry run) pending
### Plan (agreed 2026-12-11)
- **Today: path B only.** Robot suspended on the gantry, debug mode, our lowcmd bridge, arms only.
- **Later lab day: path A** (standing, Unitree balance, `arm_sdk` for arms + waist), once the lab's standing procedure is known.
- **Long term:** whole-body control with our own balance (RL / WBC).

Done and tested in sim / replay only: zenoh usrpwd auth (link not encrypted), path B (lowcmd real profile), path A (arm_sdk), `engage` / `release` / `diagnostics`, link-loss watchdog, Orin-local stop (README "Phase 5c"). Nothing of 5c has run on the real robot.

**Orin deploy state: none of 5c is there.** The last deploy from the laptop wrote `.deployed_commit` = 52ebd55 (2026-12-07 18:30, observer only; no zenoh auth, no command paths). First thing on the Orin: `cat ~/erdem_g1_ws/.deployed_commit`. `docker/stop.sh` / `run.sh` (changed in 5c) have never run on real Docker.

### Link-loss watchdog and local stop
- `real.launch.py` publishes `/g1_arm_bridge/heartbeat` at 10 Hz. `engage` needs it. None for 1 s while ACTIVE: LINK_LOST (trajectory aborted, its joints hold the measured pose, an idle arm keeps its command, goals rejected) until it is back AND `engage` is called, or `release`. It holds at full gain; it does not damp.
- Holding the measured pose lets the moving arm settle once more by about the sag (no gravity compensation, ~0.07 rad in sim). The idle arm does not move.
- The heartbeat proves the laptop process and link are alive, not that anyone is watching.
- After a laptop zenoh restart the heartbeat needs ~6 s to return (full stack on loopback; 2 s with the heartbeat alone).
- Local stop: `sudo ./docker/exec.sh /ws/docker/release_bridge.sh`. Returns to the engage pose, then damps (not instant). It needs a shell ON the Orin: if Wi-Fi is down, an SSH shell from the laptop is gone too.

### Open before any LIVE run (path B)
1. **E-stop against our stream is unverified**: step 4 below, before any motion.
2. **How to reach the Orin if Wi-Fi drops** (cable, second machine, keyboard)? Without it the only stops are the remote (unverified) and power.
3. **Ask the lab how they return the robot to normal mode** (remote sequence or reboot): their code never calls SelectMode, so our `restore` (SelectMode "ai") has never been confirmed on this robot.
4. ReleaseMode has no precondition in the SDK client or examples; follow the docs: suspended and damping / zero torque.
5. **Gravity compensation (decided 2026-12-11: yes, staged).** Arm joints only (the robot hangs by the torso: the pelvis-fixed model is wrong for the waist, PD holds it), model = the Dex3 URDF. `run_bridge_lowcmd.sh` starts it at `gravity_comp_scale` 0.0 = off; change at runtime on the Orin (ramped 2 s, refused during a trajectory). Without it pose goals miss by 35-49 mm in sim; with it (arms only) 1.0-4.5 mm, 0.4-1.1 deg. Never run on the real robot.
6. At the real resting pose (bag) the right thumb touches the hip: MoveIt rejects the start state until the shoulders are rolled out (README operator sheet, step 1).

### Tracking-error abort
- Any arm joint more than `tracking_error_limit` (0.25 rad = about 10 Nm at kp 40; 0.0 = off) from its command for 0.2 s while ACTIVE or RETURNING: state TRACKING_ABORT, trajectory aborted, that arm (and any moving one) holds its measured pose, goals rejected until `engage`, or `release`. Not in dry run.
- 0.25 because the modelled sag with compensation off reaches 0.22 rad with the arm outstretched (0.18 within `--ready` +-0.5). With gravity comp 1.0 consistent: `ros2 param set /g1_arm_bridge tracking_error_limit 0.15`.
- Damping `kd` (decided 2026-12-11): arm joints 8.0, legs and waist 1.0, default of `run_bridge_lowcmd.sh` (dry and live; logged at startup). `unitree_rl_gym` damps with kp 0, kd 8. At kd 1 a raised arm (up to ~9 Nm at the shoulder) would drop fast.

### Next lab day
Roles: A holds the remote and the power switch, B types.

**Before going (laptop)**: `scripts/tools/g1_zenoh_dryrun_test.sh` must end ALL PASS. `git status` clean (`deploy_orin.sh` sends tracked files only).

**Deploy**: open the SSH master socket `~/.ssh/g1-orin.sock`; `scripts/deploy_orin.sh`, check the list, `--go`. Orin: `sudo ./docker/run.sh`, `sudo ./docker/exec.sh`, `/ws/docker/build_ws.sh`.

**Part B, dry run (robot does not move)**: Orin shells: `run_zenoh_orin.sh`; `run_bridge_lowcmd.sh dry`; `g1_armsdk_record.py --topic /lowcmd_dryrun`. Laptop (`scripts/g1_shell.sh wifi`): `ros2 launch g1_moveit_config real.launch.py`, then `python3 scripts/tools/g1_dryrun_goals.py`. Log the model gravity torques at the resting pose: `python3 /ws/scripts/tools/g1_gravity_check_real.py --model-only | tee /ws/bags/tau_g_resting.txt`. Also close the launch once while engaged: the bridge must log LINK LOST. Review the recording; stop the dry bridge.

**Live.** Robot suspended, damping (L2+B), area clear. Keep one Orin shell ready with `/ws/docker/release_bridge.sh` typed.
1. Orin: `g1_motion_switcher.py check`, then `release --robot-supported`. LED / mode per docs; the tool shows /lowcmd 0 messages/s.
2. `run_zenoh_orin.sh`; `run_bridge_lowcmd.sh live`: must log "startup check passed". Recorder: `g1_armsdk_record.py --topic /lowcmd --csv /ws/bags/estop.csv`. Another shell: `ros2 bag record -o /ws/bags/<date>_estop /lowstate /lowcmd /g1_arm_bridge/diagnostics`.
3. Laptop: `real.launch.py`. Engage (gains ramp 3 s; robot must not move).
4. **E-stop check, nothing commanded to move.** A gently deflects a forearm (a few cm: under 0.25 rad, or the bridge takes the pushed pose as its new target, TRACKING_ABORT) and lets go: it springs back (our hold). A presses L2+B. Note LED, whether arms / legs go soft, and push the forearm again:
   - springs back = our /lowcmd is still obeyed: L2+B is NOT a stop. Do not move until the lab agrees on the stop method.
   - viscous or limp = the remote overrides. Note whether it stays so while we keep publishing (wait 10 s).
   End with **Ctrl-C twice** (damping at once). Do not use `release` here: it moves back to the engage pose. Write the result into this file; then restart from step 1.
5. Link check, holding still: close `real.launch.py` while engaged: LINK LOST within ~1 s, arms stay. Start it again, engage.
6. **First motions, gravity comp still OFF, single joints only:** `g1_single_joint_move.py --joint left_elbow_joint --deg 3`, then `--deg 5` on a joint of the other arm.
7. **Gravity check, holding still** (Orin shell): `python3 /ws/scripts/tools/g1_gravity_check_real.py` at scale 0.0 (the motors supply gravity through PD; costs nothing). If CONSISTENT: `ros2 param set /g1_arm_bridge gravity_comp_scale 0.5`, wait 3 s, run it again. **Only if CONSISTENT** (no SIGN / MAG): `... gravity_comp_scale 1.0`, run it once more. Otherwise set 0.0 and stop here. **Goal tolerance** is 0.15 rad (for sag with comp off; it only judges success). With scale 1.0 CONSISTENT: `ros2 param set /g1_arm_bridge default_goal_tolerance 0.05` (refused during a trajectory); if goals then abort on tolerance, the real sag is larger than in sim: go back to 0.15. Hands near the hips add contact force and the hanging torques are small, so repeat the check after `--ready` (step 8).
**Never run sim tests while the laptop launch / zenoh is connected to the Orin:** the `wifi` shell and the sim share DDS domain 0 on loopback, so test service calls would reach the real bridge.
8. Per-arm pose goals, README "Operator sheet": shoulders out, `--ready`, gravity check again, then 5 cm goals with `g1_pose_goal.py`.
9. `release` (returns, damps), Ctrl-C, `g1_motion_switcher.py restore` (robot -> zero torque). Hands later, separately.

### Abort
- Surprising motion: **Ctrl-C twice** in the bridge terminal (damping), or the power switch. L2+B only if step 4 showed it works.
- Stop from another Orin shell: `/ws/docker/release_bridge.sh` (returns first, then damps).
- Link lost (SSH / Wi-Fi / laptop): the bridge goes to LINK_LOST by itself and HOLDS; nothing more moves. It stays powered and stiff: end it with the local stop from a shell on the Orin, or the power switch. Do not close that terminal or kill -9: the motors keep the last command.
- Heartbeat back: check the robot first, then `engage` to continue or `release` to end.

## Containers on the Orin
Our old `erdem_g1` container was removed by our own `docker/stop.sh` (it did `docker rm`; since 5c it only stops, `--rm` removes). The user removed our failed build containers (keen_sammet, wonderful_allen). The three other old containers belong to others: never touch them.

## Other open items
- Zenoh allow-list: `/joint_states`, diagnostics, `engage` / `release`, the arm actions and (laptop -> Orin) the heartbeat. `scripts/tools/g1_zenoh_denial_test.py` was not rerun after adding the heartbeat.
- `zenoh_orin.json5` binds 192.168.1.164: the bind fails if DHCP changes the Orin's address.
- URDF variant: the real robot reports `mode_machine` 5; decide `g1_29dof_with_hand` vs `_rev_1_0` (README, Phase 3b-3 open item).

## Gotchas found
- **Never `pkill -f` / `pgrep -f` with patterns that appear in your own command line**: it kills your own shell (happened many times). Use `scripts/g1_stop_all.sh` / `g1_status.sh` only, and keep long inline commands free of component names.
- Multi-interface CycloneDDS on the Orin breaks `/lowstate` and Dex3 state: eth0 only.
- zenoh-bridge-ros2dds forbids `allow` and `deny` together: denial = absent from the allow-list (verified by test). Default bridge mode is `router`; CLI `-l`/`-e` REPLACE the config's endpoints. Domain is taken from `-d` (the scripts pass it explicitly).
- On the laptop `g1_shell.sh wifi` (lo, domain 0) and the simulator share lo + domain 0: do not run both.
- `rmw_cyclonedds` endpoint GIDs differ from rclcpp publisher GIDs: the in-node single-publisher guard decides ownership by count.
- The simulator's `tau_est` reads ~0; the arms start limp and fall onto the hips until the bridge starts; start the bridge soon after the simulator.
- `ros2 action list` on the zenoh client side stays empty (the bridge only mimics client-side endpoints); use the bridge log ("Route Action Client ... created") instead.
- ROS setup files fail under `set -u`: wrap with `set +u; source ...; set -u` (fixed on main in 383605f).
- Local tests that use `ros2 topic ...` should pass `--no-daemon`.
