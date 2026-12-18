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

## 2026-12-18 afternoon real-robot session (facts)
- **Hands enabled** on the real robot: bridge started with `-p hands_enabled:=true` (`g1_up.sh` via `G1_BRIDGE_ARGS`). Code: `de9833f` + `439b5c9` on session/20261216 (cherry-picked here as `3888d59` + `4e383aa`): hand kp ramp-in 2 s, hand damping on L2+B, hand velocity-cap reference, start tolerance on clamped hand joints, `g1_hand.py` (open/close/grasp/pinch/point, `--joint`, `--set`), aliases, hand groups in `real.launch.py` (<= 0.25 rad/s). The Orin has `de9833f` deployed (`439b5c9` only touches laptop files).
- **Left hand:** open/close worked. Then left `middle_0` (motor 3) went to `mode 0`, `motorstate 512` (0x200) after a grasp pressed against the body (it was also exposed to the 17:11 test goals). It stays at q -0.898; later left-hand goals end `goal tolerance violated` (0.898 rad, error -5). The other six left motors: mode 1, motorstate 0. At a later read right `middle_0` also showed mode 0 / motorstate 512 (q -0.02).
- **Right hand grasp:** the fingers overlap because `thumb_0` stays about 0; right `middle_0` stopped 0.54 rad short.
- **`g1_pose --xyz` closed loop on the real robot:** 11 mm -> about 4 mm to the original target with 1 correction. The printed `error to goal` is measured against the re-aimed goal, not the original target (to fix).
- **17:11 incident:** `g1_hand_test.py` (fake robot, node `/g1_arm_bridge`, `~/engage`, hand-controller goals, heartbeat) ran on domain 0 while `g1_laptop_up.sh` was connected. Through the zenoh allow-list the real bridge received the engage call (refused, already ACTIVE) and 13 hand goals between 17:11:39 and 17:11:59: 4 executed and succeeded (real Dex3 hands moved: left at 17:11:39, 45, 49, right at 17:11:50), 9 rejected by the 0.05 rad start tolerance. No arm goals. The fake `/lowstate`, `/dex3/*/state` and its L2+B were not routed (not in the allow-list, either direction). The E-STOP at 17:12:19 was not from the fake.
- **17:49 left arm torque loss:** state stayed ACTIVE, weight 1.0, `left_shoulder_pitch` command -1.511 at kp 40 (arm raised since 17:48:30). At about 17:49:13.5 the measured angle fell from -1.455 to -0.38 in about 0.5 s while tau_est went from -10.7 Nm to about 0; other left joints moved too, the right arm did not. TRACKING_ABORT 17:49:13.96 (0.719 rad). Afterwards all arm motors read mode 0; `left_shoulder_pitch` 71 C (next hottest left joint 61 C, right shoulder pitch 58 C) after about 40 s at about 10.7 Nm. Likely thermal/overcurrent protection, **unconfirmed**. No engage/release/heartbeat/parameter event, no zenoh event in 17:45-17:50.
- **15:44 recorder gap:** `20261218_151923_record.csv` has a 0.43 s gap at 15:44:05.9, which the recorder reports as engagement 1 (weight first 1.0). The full-rate lowcmd log has no gap over 0.05 s and the bridge state did not change: recorder stall, bridge fine.
- Ended with L2+B; robot powered off afterwards.
- **Logs:** laptop `~/erdem_g1_ws/logs/real/20261218/` (gitignored) with sha256 lists (`orin_sha256_closed.txt` for sessions 151923 and 170544; `orin_sha256_live_snapshot.txt` for session 172420, whose files were copied as byte-count snapshots while the recorder was still writing: the `.csv.gz` ends without a gzip trailer). The ssh master was closed afterwards.

### Next tasks (robot-less, in this order)
1. **Thermal:** add per-motor temperature, mode and motorstate to the recorder and `g1_diag`; bridge warns at 60 C and refuses new goals / ramps the arms down at a threshold researched from Unitree docs (find the G1 motor protection thresholds). Operator rule: lower the arms between tests.
2. **Test isolation, permanent:** every test script and `g1_shell.sh sim` force a non-zero `ROS_DOMAIN_ID` and refuse to run if a zenoh bridge or `real.launch.py` is up on domain 0.
3. **Dex3:** software reset for a faulted motor vs power cycle; bridge flags mode 0 / motorstate != 0 and stops that hand; `g1_hand` stops a goal when a finger stalls; grip torque limit.
4. **Grasp redesign:** `thumb_0` rotation and non-colliding finger angles from Unitree's Dex3 examples, sim-tested.
5. `--xyz` error print against the original target.
6. Gravity comp calibration from tau_est vs tau_g.
7. Rotate the zenoh password (it was printed in a session transcript on 2026-12-18).
8. Contact mode design.

## 2026-12-14 real-robot session
Robot suspended, gravity comp scale 0.0, hands disabled. Orin deployed with `2c7ec00`; laptop side from the worktree `~/erdem_g1_ws_session` (same commit). Logs: `logs/real/20261214/` on the laptop (not in git).

- Bridge ran in tmux session `erdem_g1` on the Orin host, so a dropped SSH session cannot signal it.
- Double Ctrl-C through `tmux send-keys` + `docker exec`, dry bridge engaged: PASS (second signal 0.29 s after the first, `DAMPING now`, exit 0).
- Mode release `ai` -> `''`, `/lowcmd` 995 -> 0 messages/s.
- Remote monitor saw L2+B: PASS.
- Live L2+B e-stop: PASS (STOPPED latched, second engage refused, forearm moved easily by hand). Restart with g1_down + g1_up worked.
- Engage: |command - measured| <= 0.0019 rad.
- Shoulders out with `g1_joint`: left measured 24.7 deg, right -21.1 deg (targets 48 / -27 not reached). `g1_pose --ready` was not run.
- First RViz Plan -> Execute on the real arm worked (two left-arm trajectories, 39 s each; left roll reached 36 deg).
- Ended with L2+B (damping 1.00 s), then Ctrl-C and g1_down. `foreign_messages` 0, max command velocity 0.491 rad/s.

### Findings
- Without gravity comp the arms sag below the command: shoulder roll 2.6 to 8.5 deg during the `g1_joint` steps; worst overall 0.177 rad (10.1 deg, left shoulder pitch, during an RViz move), about 70 % of the 0.25 rad abort limit.
- `g1_joint` steps from the measured angle, so each step first pulls the command back by the sag. Later +10 deg steps gained only about 2 deg.
- Laptop alias bug: `g1_engage` / `g1_release` print only the last (blank) line of the reply. Session workaround, in the control shell: `_g1_trigger() { timeout 15 ros2 service call "/g1_arm_bridge/$1" std_srvs/srv/Trigger | grep success; }`
- Engage sent before `command publisher on /lowcmd created` is refused `not ready` (safe).
- The left wrist roll reads about 0.01 rad past the URDF limit (-1.983 vs -1.972); the bridge clamps it and warns.

### Next steps (in order)
Without the robot:
1. Fix the alias.
2. ~~`g1_joint` option to step from the commanded angle~~ (waiting for gravity comp).
3. Safe-return fix starting from `1806336` (timeboxed).
4. Regression and full rehearsal.
5. A tested commit.

On the robot:
1. Staged gravity comp, suspended: shoulders out as far as comp off allows, then 0 -> 0.5 -> 1.0, comparing tau_est with the model and watching max_error (steps and stop criteria: "Next robot session", 19-26b).
2. Shoulders to 48 / -27, `g1_pose --ready`, RViz per-arm moves.
3. Tighten tolerances.

## In progress (WIP checkpoint 2026-12-14, NOT fully tested: do not deploy)
- A, laptop alias bug: done, `e65dc2d` (test: `scripts/tools/g1_aliases_test.py`).
- B, `g1_joint` inward dip: decided to wait for gravity comp, no safety-logic change. Add the read-only `cmd/<joint>` diagnostic with the next bridge change (safe return).
- Recorder: `g1_up.sh` now also writes `logs/<stamp>_lowstate.csv.gz` and `_lowcmd.csv.gz` (all 29 motors, IMU, gains, tau ff, state, scale, tau_g; columns in `scripts/tools/g1_fulllog.py`, test `g1_recorder_test.py`). About 18 MB/min plus the old CSV's 10 MB/min. CPU on the Orin not measured yet (55 % of a laptop core, niced).
- IK: `left_arm` / `right_arm` use pick_ik (was KDL, fallback commented in `kinematics.yaml`). **Needs `sudo apt install ros-jazzy-pick-ik` on the laptop**; `real.launch.py` refuses to start without it. Compare solvers: `scripts/tools/g1_ik_compare.py`.
- `g1_pose --print-current` and `--xyz` beyond one call's limits (steps toward the target); operator steps under "Moving the palm to a point". Tested in `g1_pose_rehearsal.py`.
- Gravity check failure no longer ends the session: branch F1-F4 in the session sheet, scripted in `g1_session_rehearsal.py`.
The Orin still has `2c7ec00` (see the 2026-12-14 session below). Never use its release / Ctrl-C once / g1_down with the arms raised (hands into the hips); end with L2+B.

Since `0f0e02c`:
- Safe return now checks each arm's path for collisions before moving (`safe_return.hpp`): full return, else shoulder roll out only, else no powered motion; then kp ramps down. Loading the model adds ~1.2 s to bridge startup; the check takes median ~0.2 s, max ~5 s on the laptop (Orin: unknown).
- Passed on this code: `g1_return_test.py`, params whitelist (213 checks), e-stop (extended), lowcmd, link, replay, gravity scale, zenoh dry run, tracking, armsdk, none mode, guard, MoveIt, bridge safety. (The return test ran before the last change, which only added rejection log lines.)
- **Open:** `g1_return_geometry.py --poses 600`: 1 of 3601 chosen paths judged unsafe. The start pose has the left hand 4 cm inside the pelvis model (physically impossible); the path leaves it, dips again from -1.0 to -2.1 cm, and the bridge's coarser sampling (0.03 rad vs 0.02) steps over the first peak. Not fixed.
- README / HANDOFF instructions below are NOT updated for any of this.

### Older notes (2026-12-11)
**Do not deploy this commit to the Orin before the items below are done.** Last fully tested state: `2c7ec00` (all suites passed there; its `release` after `--ready` drives the hands into the hips).

**1. Safe return** (`startReturn` / `nextReturnPhase` in `g1_arm_bridge`): implemented and **builds**; the bridge has **never been run** with it. Order: shoulder rolls out to 0.85 rad, elbows + wrists, shoulder yaw, shoulder pitch, roll in to 0.85; kp ramp now 3 s (was 1 s); rolls never brought back in under power. Same path for release, Ctrl-C once, release after LINK_LOST / TRACKING_ABORT; faults and L2+B do not move.
- Offline sweep (`g1_return_geometry.py --poses 150`, replica of the path, 2 cm criterion), final joint order, stopped after 6 of 8 sets: front workspace no sag L/R and sag L/R: **0 failures** (worst 5.8 / 6.8 / 6.4 / 6.2 cm). Whole joint range no sag: left **1 failure** (1.0 cm, left wrist to head, from [-2.86, -1.08, 1.6, 0.86, -1.12, 0.63, -1.19]: arm overhead behind the back; no joint order or park angle tried changes it), right 0 (6.2 cm). **Whole joint range with sag: not run for this order.**
- Earlier orders failed (hand into the hip, 0.0 cm): yaw together with or before the elbow, and pitch before yaw.
- `g1_return_test.py` (real bridge + sagging fake robot: after `--ready`, after a reaching move, SRDF ready, hard poses, link loss, Ctrl-C): **written, never run**.
- Clearance is not guaranteed for arbitrary poses (no collision-aware planning; other arm and obstacles ignored). Offline model only.

**2. Parameter whitelist** (`gravity_comp_scale` [0,1], `default_goal_tolerance` [0.03,0.2], `tracking_error_limit` [0.1,0.3], everything else rejected and logged): builds, **not tested at all** (incl. undeclared names and through zenoh).

**3. Gravity-comp steps** (session steps 21-26, `g1_tool.sh gravity`): written, **not rehearsed**; `g1_tool.sh gravity` never run.

**Not rerun since the last bridge change** (all of them): `g1_lowcmd_test.py`, `g1_link_test.py`, `g1_replay_test.py`, `g1_armsdk_test.py` (not run in this whole session), `g1_tracking_test.py`, `g1_gravity_scale_test.py`, `g1_zenoh_dryrun_test.sh`, `g1_estop_test.py`, session-script rehearsal. The expectations in lowcmd / replay / armsdk tests were edited for the new return and have not run either.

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
1. **Checked on the real robot 2026-12-11: L2+B does NOT stop us** (debug mode, bridge ACTIVE: nothing happened). Ctrl-C once: ACTIVE -> RETURNING -> RAMP_OUT -> DAMPING -> IDLE, clean. Since then the bridge has its own L2+B e-stop (README "Remote e-stop"), tested with a fake robot and with a real L2+B press found in the 2026-12-07 recording (not yet live on the robot): verify the bits with `g1_remote_monitor.py`, then press it, before any commanded motion.
2. **How to reach the Orin if Wi-Fi drops** (cable, second machine, keyboard)? Without it the only stops are the remote (unverified) and power.
3. **Ask the lab how they return the robot to normal mode** (remote sequence or reboot): their code never calls SelectMode, so our `restore` (SelectMode "ai") has never been confirmed on this robot.
4. ReleaseMode has no precondition in the SDK client or examples; follow the docs: suspended and damping / zero torque.
5. **Gravity compensation (decided 2026-12-11: yes, staged).** Arm joints only (the robot hangs by the torso: the pelvis-fixed model is wrong for the waist, PD holds it), model = the Dex3 URDF. `run_bridge_lowcmd.sh` starts it at `gravity_comp_scale` 0.0 = off; change at runtime on the Orin (ramped 2 s, refused during a trajectory). Without it pose goals miss by 35-49 mm in sim (correction: an earlier report said "5 cm forward went 2 cm back"; the forward move was +1.9 / +1.3 / -3.5 cm, forward but short and down); with it (arms only) 1.0-4.5 mm, 0.4-1.1 deg. Never run on the real robot.
6. At the real resting pose (bag) the right thumb touches the hip: MoveIt rejects the start state until the shoulders are rolled out (README operator sheet, step 1).

### Tracking-error abort
- Any arm joint more than `tracking_error_limit` (0.25 rad = about 10 Nm at kp 40; 0.0 = off at startup only, runtime range 0.1-0.3) from its command for 0.2 s while ACTIVE or RETURNING: state TRACKING_ABORT, trajectory aborted, that arm (and any moving one) holds its measured pose, goals rejected until `engage`, or `release`. Not in dry run.
- 0.25 because the modelled sag with compensation off reaches 0.22 rad with the arm outstretched (0.18 within `--ready` +-0.5). With gravity comp 1.0 consistent: `ros2 param set /g1_arm_bridge tracking_error_limit 0.15`.
- Damping `kd` (decided 2026-12-11): arm joints 8.0, legs and waist 1.0, default of `run_bridge_lowcmd.sh` (dry and live; logged at startup). `unitree_rl_gym` damps with kp 0, kd 8. At kd 1 a raised arm (up to ~9 Nm at the shoulder) would drop fast.

### Next robot session (robot SUSPENDED, hands disabled; gravity comp starts OFF, staged on at steps 21-26)
Roles: A holds the remote and the power switch, B types. One command per step. Orin commands run in `~/erdem_g1_ws` on the Orin; two Orin terminals (bridge, spare) and two laptop windows (RViz, control shell).
**Never run sim tests while the laptop launch / zenoh is connected to the Orin** (shared DDS domain 0 on loopback).
**First, on the Orin side (before anything else):** copy the full `~/erdem_g1_ws/logs/20261218_172420_*` files to `~/erdem_g1_ws/logs/real/20261218/` on the laptop with checksums; the copy there is a truncated snapshot (byte-count prefix of files the recorder was still writing, `.csv.gz` without gzip trailer). Needs the ssh master.
**Ending:** L2+B (damping, no motion) or the safe release (README "Safe release": shoulders out, joints back, arms sink). The safe release has only run in sim: first time on the robot, keep a thumb on L2+B.

| # | Where | Command | Look for |
|---|---|---|---|
| 1 | robot | power on, hang on the gantry | boots, arms hang, feet clear |
| 2 | laptop | `ping -c 3 192.168.1.164` | 3 replies |
| 3 | laptop | `ssh -fNM -S ~/.ssh/g1-orin.sock unitree@192.168.1.164` | returns to the prompt |
| 4 | laptop | `scripts/deploy_orin.sh` | list includes `docker/g1_up.sh`, no untracked warning |
| 5 | laptop | `scripts/deploy_orin.sh --go` | ends without error |
| 6 | Orin A | `sudo ./docker/run.sh` | `running: erdem_g1` |
| 7 | Orin A | `sudo ./docker/exec.sh /ws/docker/build_ws.sh` | build summary, no failed package |
| 8 | Orin A | `sudo ./docker/g1_tool.sh mode check` | `name='ai'` |
| 9 | Orin A | `sudo ./docker/g1_tool.sh mode release --robot-supported` | `name=''`, `/lowcmd` 0 messages/s, LED solid yellow |
| 10 | Orin A | `sudo ./docker/g1_tool.sh remote` (press L2+B, then Ctrl-C) | `pressed: L2 + B`, "would STOP" line. **ALL ZEROS or other buttons: stop here** |
| 11 | Orin A | `sudo ./docker/g1_up.sh live` (type `live`) | "startup check passed", no TRACKING_ABORT |
| 12 | Orin B | `sudo ./docker/g1_status.sh` | state IDLE, `remote_data: true`, 3 processes running; type `sudo ./docker/exec.sh /ws/docker/release_bridge.sh` without Enter (does the safe release) |
| 13 | laptop | `scripts/g1_laptop_up.sh` | RViz opens, control shell prompt |
| 14 | control | `g1_engage` | success; robot does not move |
| 15 | remote | press L2+B | arms go limp (push a forearm), bridge logs REMOTE E-STOP, `g1_diag` STOPPED. **If it stays stiff: Ctrl-C twice in Orin A, stop the session** |
| 16 | Orin A | `sudo ./docker/g1_down.sh` | bridge, recorder, zenoh stopped |
| 17 | Orin A | `sudo ./docker/g1_up.sh live` | "startup check passed" |
| 18 | control | `g1_engage` | success (wait ~6 s for the heartbeat if refused) |
| 19 | control | `g1_joint --joint left_shoulder_roll_joint --deg 10 --stay` | arm moves outward only. Comp is off, so **do not chase 48 deg**: repeat until a step gains less than ~3 deg (2026-12-14: about 24.7 deg) and stay there |
| 20 | control | `g1_joint --joint right_shoulder_roll_joint --deg -10 --stay` | same, towards -27 (2026-12-14: about -21.1 deg). Hands clear of the body on both sides, else stop: 32 A |
| 21 | control | `g1_gscale 0.0` | accepted |
| 22 | Orin B | `sudo ./docker/g1_tool.sh gravity` (arms still) | CONSISTENT (no SIGN / MAG). **Otherwise go to F1 (below the table)** |
| 23 | control | `g1_gscale 0.5` (wait 5 s, thumb on L2+B; at the roll reached in 19-20) | arms rise a little, no jerk |
| 24 | Orin B | `sudo ./docker/g1_tool.sh gravity` | CONSISTENT. **Otherwise go to F1** |
| 25 | control | `g1_gscale 1.0` (wait 5 s, thumb on L2+B) | arms rise to about the commanded angles |
| 26 | Orin B | `sudo ./docker/g1_tool.sh gravity` | CONSISTENT. **Otherwise go to F1** |
| 26a | control | `g1_joint --joint left_shoulder_roll_joint --deg 10 --stay` | with comp 1.0: repeat until measured >= 48 deg (none if 25 already lifted it there) |
| 26b | control | `g1_joint --joint right_shoulder_roll_joint --deg -10 --stay` | with comp 1.0: repeat until measured <= -27 deg. **Do not start 27 before 26a and 26b are both reached** |
| 27 | control | `g1_pose --arm left --ready` | read plan, `y`; repeat until "from the working posture" with no "run again" (about 7). If REJECTED: stop, more shoulder roll |
| 28 | control | `g1_pose --arm right --ready` | same (about 5) |
| 29 | RViz | group `left_arm`, move marker a few cm, **Plan**, inspect, **Execute** (never Plan & Execute) | only the left arm, hand away from the body |
| 30 | RViz | same for `right_arm` | same |
| 31 | RViz | group `both_arms`, goal state `ready`, Plan, inspect, Execute | only if 27 and 28 both finished; hands stay in front, far from the body |
| 32 | end | **A:** press L2+B (arms sink at once, STOPPED). **B:** `g1_release`, `y` (thumb on L2+B) | B: shoulders go out, elbows then yaw then pitch go back, arms sink over 3 s, state IDLE. A hand heading for the body: L2+B |
| 33 | Orin A | `sudo ./docker/g1_down.sh` | all stopped, recorder summary |
| 34 | laptop | `exit` in the control shell | "launch stopped" |
| 35 | Orin A | decide: `sudo ./docker/g1_tool.sh mode restore` (never tested) or leave damped and power off | |

**Moving the palm to a point** (control shell, after 28, i.e. comp 1.0 and both arms at `--ready`):
1. `g1_pose --arm left --print-current` prints the palm position in the `pelvis` frame (metres; x forward, y left, z up), ready to paste. Moves nothing.
2. Pick a target by changing those numbers, e.g. 8 cm higher = add 0.080 to z: `g1_pose --arm left --xyz 0.230 0.250 0.100`
3. Read the plan in RViz and in the terminal, `y`. If it prints `run the same command again`, run the same line again, until `TARGET REACHED`.
4. Orientation stays as it is at each call. To pin one, add `--rpy R P Y` (degrees; `--print-current` prints it).
5. `target is unreachable` / `too close to the body`: nothing was sent, pick another point. `TARGET REACHED` means within 1 cm: with comp off the sag is larger than that and it will keep asking to run again.

**Stop criteria for the comp stages (21-26b):**
- **L2+B at once:** a jerk, buzzing or oscillation, an arm still moving more than a few seconds after the 2 s ramp, or a hand heading for the body.
- **Go to F1:** gravity check not CONSISTENT (SIGN or MAG on any joint, or no verdict), an arm sinks when the scale goes up, or `max_error_rad` in `g1_diag` is larger after a stage than before it.
- **L2+B, end the session:** TRACKING_ABORT at any point. Do not re-engage to continue the stages.
- **Stop stepping (26a / 26b):** a `g1_joint` step that fails or does not move the arm outward. Do not repeat it; go to 32.

**If the gravity check fails (F1-F4).** The session does not have to end, but it stays at the posture reached in 19-20.

| # | Where | Command | Look for |
|---|---|---|---|
| F1 | control | `g1_gscale 0.0` (thumb on L2+B), wait 5 s, then `g1_diag` | the bridge ramps the torque out over 2 s; the arms sink back by the sag, no jerk; `gravity_comp_scale` 0. Refused because a trajectory is running: let it finish, send it again |
| F2 | | **from here on:** no 26a / 26b (no 48 / -27), no `--ready`, no `both_arms` goal, no other `g1_gscale` | |
| F3 | RViz or control | small moves of one arm only, as on 2026-12-14: RViz a few cm, **Plan**, inspect, **Execute**; or e.g. `g1_pose --arm left --dxyz 0 3 0` | same limits as always (10 cm / 20 deg per call, 0.5 rad, 5 cm clearance). REJECTED: pick another move, never `--unsafe-limits` |
| F4 | remote | **end with L2+B** (32 A), not `g1_release` | STOPPED, arms limp. Then 33-35 |

Rehearsed 2026-12-16 in MuJoCo with `g1_session_rehearsal.py` (session scripts with stand-ins, this order incl. 19-26b, 27-28, 31, 32 B, 33): all pass; comp off the left shoulder stalls at 41 deg (known), and at scale 1.0 the arms rose to +49 / -34 deg without further steps. The gravity check judged only 2 joints at 0.0 and 0.5 and 3 at 1.0. Not rehearsed: RViz clicking, real contact, the real remote. On the real robot the sag is larger: tracking abort is 0.25 rad.

### Abort
- Any surprise: **L2+B** (once step 10 and 15 passed), else **Ctrl-C twice** in the bridge terminal, or the power switch.
- Link lost: the bridge holds (LINK_LOST), powered and stiff: L2+B. Do not close its terminal or kill -9.
- `/ws/docker/release_bridge.sh`: the safe release (it moves; not an instant stop).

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
