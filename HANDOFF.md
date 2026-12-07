# HANDOFF - branch wip/5b-zenoh (Phase 5b-fix: eth0-only DDS on the Orin + zenoh laptop link)

Branch is a checkpoint made because the usage limit was running low. `main` (383605f) is the last clean state. Nothing here was deployed to the Orin.

## State on the Orin (nothing publishes commands)
- `~/erdem_g1_ws` was deployed from **main at 383605f** (`.deployed_commit`), i.e. WITHOUT any of this branch (still has the old `config/cyclonedds_orin.xml` with eth0 + wlan0, which is wrong, see below).
- Container `erdem_g1` is running; the image `erdem_g1:jazzy` was built from 383605f (no zenoh binary in it); the workspace in `/ws` is built (g1_arm_bridge + g1_description).
- Nothing on the Orin publishes `/lowcmd`, `/arm_sdk`, `/dex3/*/cmd` or `/api/*` (bridge only with `output_mode:=none`). Findings reported by the user: with eth0+wlan0 in one participant `/lowstate` ~19 Hz, `/dex3/left/state` absent; with eth0 only `/lowstate` ~1042 Hz, `/dex3/left/state` ~831 Hz. `/arm_sdk` has 1 idle bare-DDS RELIABLE publisher endpoint (no messages) + the robot's BEST_EFFORT subscriber.
- I ran nothing on the Orin in this task.

## Done and tested (laptop only, all through scripts, nothing left running)
- `config/cyclonedds_orin.xml`: eth0 only, `AllowMulticast spdp`. `config/cyclonedds_wifi.xml`: lo only (laptop). `g1_shell.sh wifi` uses lo (was wlp0s20f3).
- zenoh-bridge-ros2dds pinned to **1.10.2**; x86_64 standalone in `deps/zenoh/bin1.10.2` (untracked, sha256 d6c3ff1c...06bc verified); arm64 zip sha256 af4ee9ee...b9da verified and its contents inspected (binary needs only libc/libm/libgcc_s), NOT executed.
- `config/zenoh_orin.json5` (router, listens only tcp/192.168.1.164:7447, scouting+gossip off, no connect endpoints, allow-list) and `config/zenoh_laptop.json5` (client -> 192.168.1.164:7447, same allow-list mirrored).
- `scripts/run_zenoh_laptop.sh` (PID-managed; `--test-orin` / `--test-laptop` for the local test), `docker/run_zenoh_orin.sh`, `g1_status.sh` zenoh section (sockets, warns on 192.168.1.110), `procmgr.sh` orphan exe list, `run_bridge_stack.sh --name/--domain`, `sim.launch.py start_bridge/start_moveit`.
- **Local two-domain zenoh test PASSED** (simulator + bridge + router bridge on domain 0 = "Orin"; MoveIt + client bridge on domain 7 = "laptop"; endpoints overridden to 127.0.0.1:7447):
  - `g1_moveit_test.py` through zenoh: ALL PASS (tip errors 2.30 / 2.33 mm, hand tests included).
  - `scripts/tools/g1_zenoh_denial_test.py 7 0`: ALL PASS. Domain 7 sees only `/joint_states` (91 Hz) + MoveIt's own topics; no `/lowstate`, `/lowcmd`, `/arm_sdk`, `/dex3/*`, `/lf/*`. Endpoints created on every denied topic in domain 7 changed nothing in domain 0.
  - Sockets: router bridge listens only on 127.0.0.1:7447, client has one connection, no multicast scouting socket (UDP 7400.../9150... are the embedded DDS).
- `docker/Dockerfile.orin` installs the arm64 bridge from `docker/vendor/` (version + sha256 pinned; build containers on the Orin cannot reach github.com:443). `deps.repos` header and README "Fresh setup" step 3b record URL + sha256.

## OPEN - prerequisite of Phase 5c: authentication on the zenoh link
Both bridges run with `auth: None` and `access_control` disabled, so anyone on the lab Wi-Fi can connect to `tcp/192.168.1.164:7447`. Today that exposes only `/joint_states`; once the `follow_joint_trajectory` action servers and `engage`/`release` services are live, any Wi-Fi client could send goals to the robot. **Do not enable any command path before** adding authentication on both bridges (usrpwd with credentials kept out of git, or TLS/mTLS) and testing that a client without credentials is rejected.

## Unfinished / untested
- The Dockerfile change and `docker/run_zenoh_orin.sh` are **untested** (needs the Orin: `sudo docker/build.sh`). The arm64 binary was never run.
- Real Wi-Fi path untested: `zenoh_orin.json5` binds the wlan0 address 192.168.1.164 (bind fails if DHCP changes it); the real laptop client never connected to the Orin. `/joint_states` rate and latency over Wi-Fi unknown.
- Allow-list entries `/g1_arm_bridge/diagnostics`, `/g1_arm_bridge/engage`, `/g1_arm_bridge/release` are placeholders: the bridge has no such topic/services yet. In `output_mode none` it has no action servers either, so over the real link only `/joint_states` flows.
- README on this branch is updated (Real robot section) but not re-read end to end. Not committed to main, not deployed, not pushed to main.
- The bridge on the Orin (`output_mode:=none hand_state_source:=topic gravity_comp:=false`, needs `robot_description` as a param) has no ready-made launch command yet: `ros2 run` with a params file generated from `xacro g1.urdf.xacro` (see `scripts/tools/g1_none_mode_test.py` for how), because the URDF is too long for `-p`. g1_moveit_config (xacro) is not built in the container (no MoveIt there), so generate the URDF on the laptop or use `g1_description/urdf/g1_29dof_with_hand.urdf` directly as the `robot_description` param (the bridge only needs joint limits, gravity model is unused with comp off).
- Step 8 (laptop RViz with g1_description showing the real pose without joint_state_publisher) not done: `display.launch.py` always starts joint_state_publisher_gui, needs a launch arg to disable it.

## Next steps (current task 5b-fix)
1. Review/merge this branch into main (or cherry-pick), `git diff main...wip/5b-zenoh`.
2. `scripts/deploy_orin.sh` (dry-run, then `--go`). Then give the user the Orin commands:
   `cd ~/erdem_g1_ws && sudo ./docker/build.sh` (new image with zenoh), `sudo ./docker/stop.sh && sudo ./docker/run.sh`, `sudo ./docker/exec.sh /ws/docker/build_ws.sh` only if sources changed (they did: bridge sources unchanged since 383605f? check `git diff 383605f..HEAD -- src/`: only `sim.launch.py` changed, so the workspace rebuild is not needed).
3. Inside the container (`sudo ./docker/exec.sh`): `ros2 topic hz /lowstate` (5 s), `ros2 topic echo --once --no-arr /lowstate | head`, `ros2 topic hz /dex3/left/state`; start the bridge (`ros2 run g1_arm_bridge g1_arm_bridge --ros-args --params-file <yaml with robot_description, output_mode none, hand_state_source topic, gravity_comp false>`; hand topics default to `/dex3/{left,right}/state`); check `/joint_states` rate; publisher counts on `/lowcmd` (expect only Unitree's 2), `/arm_sdk` (expect the 1 idle endpoint), `/dex3/*/cmd`; then `docker/run_zenoh_orin.sh` in a second `exec.sh` shell.
4. Laptop: `scripts/g1_shell.sh wifi`; `scripts/run_zenoh_laptop.sh`; `ros2 topic hz /joint_states`; check `g1_status.sh` shows exactly one connection to 192.168.1.164:7447 and none to 192.168.1.110. Then RViz with g1_description (add the display-launch arg first). Report Wi-Fi rate/latency.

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

## Verified on the laptop (2026-12-07, simulator on lo)
- `docker/run_bridge_observer.sh` (`G1_WS_DIR`, `G1_SKIP_ENV=1`): with `-p hand_state_topic_{left,right}:=/lf/dex3/{left,right}/state` `/joint_states` is 100 Hz with 43 joints, no command publishers. Without the overrides the bridge only warns "waiting for Dex3 state on /dex3/left/state and /dex3/right/state": that was the cause of the empty `/joint_states`. The real robot uses the default names.
- `display.launch.py joint_state_publisher:=false`: only robot_state_publisher + RViz (fixed frame pelvis); `/joint_states` has one publisher (the observer) and TF is produced.
