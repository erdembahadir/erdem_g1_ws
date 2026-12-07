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

## OPEN - prerequisite of Phase 5c: authentication on the zenoh link
Both bridges run with `auth: None` and `access_control` disabled, so anyone on the lab Wi-Fi can connect to `tcp/192.168.1.164:7447`. Today that exposes only `/joint_states`; once the `follow_joint_trajectory` action servers and `engage`/`release` services are live, any Wi-Fi client could send goals to the robot. **Do not enable any command path before** adding authentication on both bridges (usrpwd with credentials kept out of git, or TLS/mTLS) and testing that a client without credentials is rejected.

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
