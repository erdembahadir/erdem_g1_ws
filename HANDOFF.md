# HANDOFF - Phase 5b-fix done (merged into main, 2026-12-07)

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
Zenoh usrpwd auth done (loopback-tested: no / wrong credentials rejected; link not encrypted). Path B (lowcmd real profile) and path A (arm_sdk) implemented and sim-tested (README "Phase 5c"). Nothing has run on the real robot; deployed but the Orin workspace is not rebuilt yet.

### Open before any LIVE run (path B)
1. **E-stop against our stream is unverified.** In debug mode our bridge writes /lowcmd at 500 Hz; whether the remote's L2+B still damps then is unknown. Confirm with the lab; have a person at the power switch.
2. **An SSH / Wi-Fi drop does not stop the bridge** (`docker exec` does not forward the hangup): it keeps holding. Recovery: new shell -> `ros2 service call /g1_arm_bridge/release std_srvs/srv/Trigger`.
3. **Ask the lab how they return the robot to normal mode** (remote sequence or reboot): their code never calls SelectMode, so our `restore` (SelectMode "ai") has never been confirmed on this robot.
4. ReleaseMode has no precondition in the SDK client or examples; follow the docs: suspended and damping / zero torque.
5. No gravity compensation at kp 40: sim sag ~0.07 rad, pose-goal tip error 61-64 mm.

### 5d sequence (draft; final after the dry-run analysis)
Roles: A holds the remote and the power switch, B types. Robot suspended, damping (L2+B), area clear.
1. Orin: observer-free container; `g1_motion_switcher.py check`; then `release --robot-supported`. LED / mode per docs; tool shows /lowcmd 0 messages/s (and publisher count, open item 3).
2. zenoh on the Orin; `run_bridge_lowcmd.sh live`: must log "startup check passed". Recorder in another shell: `--topic /lowcmd`.
3. Engage (gains ramp 3 s; robot must not move). 4. `g1_single_joint_move.py --joint left_elbow_joint --deg 3`. 5. `--deg 5` on a joint of the other arm; shoulder_roll `--stay` if needed for planning.
6. RViz named states (home, ready), then one pose goal. 7. Release (returns, damps), Ctrl-C, `g1_motion_switcher.py restore` (robot -> zero torque). Hands later, separately.
Abort at any surprise: Ctrl-C twice; L2+B / power.

## Containers on the Orin
Our old `erdem_g1` container was removed by our own `docker/stop.sh` (it did `docker rm`; since 5c it only stops, `--rm` removes). The user removed our failed build containers (keen_sammet, wonderful_allen). The three other old containers belong to others: never touch them.

## Other open items
- Allow-list entries `/g1_arm_bridge/diagnostics`, `engage`, `release` are placeholders: the bridge has no such topic or services; in `output_mode none` it has no action servers.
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
