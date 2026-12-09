# Project Roadmap — humanoid_bridge

> One per repo. Planned work only, one item per task. Finished items are
> deleted; git history is the log.

_Last updated: 2026-12-05 · codebase-health job_

## Items

### Hand path

Built, compiled and verified against the fakes (`tools/test.sh`, all stages
pass on both CycloneDDS and Fast DDS). Design in `docs/hands_path.md`. What is
left needs hardware:

- [ ] Confirm the Dex3 read order on the lab G1 (Dex3 mounted 2026-10-20):
  bend one left-hand finger and watch which side and which motor index answers.
  `dex3_probe --iface <if>` read mode is what answers it. Also bend the right
  index finger: Unitree's enum (psi0 teleop) puts right index before middle on
  motors 3–6, our config and `DEX3_ORDER` put middle first.
  **Done when:** `g1_stack/robot.py`'s UNCONFIRMED note on hand order is gone
  or corrected, and `hand_from_pose` is checked against a real hand.
- [ ] Gantry run of Ready with the hands: press Ready in the commander, both hands open
  and hold; read the finger motor temperatures after 5 min at the open hard stop.
  **Done when:** both hands open on the G1, and `hand_ready_q` stays at zeros or
  moves off the hard stop by a measured margin.
- [ ] Left-hand state gaps: `/dex3/left/state` drops out for up to 1 s on the G1
  (commander, 2026-10-23); the bridge releases the hand after 0.2 s.
  **Done when:** the cause is known and the left hand state has no gap over 0.2 s.
- [ ] Decide whether the bridge should republish hand state as a
  `bridge_interface` message, so `g1_stack` can drop its raw-DDS hand reader.
  Blocked on whether the Jetson ever needs hand state.
  **Done when:** either the message exists and `g1_stack` uses it, or the
  duplication is documented as deliberate.

### psi0 gates

Decided and fake-tested on `g1-web-interface` (`docs/psi0_gates.md`).

- [ ] Leg speed limit: measure GEAR's leg target speeds in the MuJoCo rehearsal; `q_rate_limit_default` is 6.0 until then.
  **Done when:** the default is set from the measured max plus margin.
- [ ] IMU trip: measure the standing tilt under GEAR and psi0 in the rehearsal, then lower `imu_rpy_threshold` from 1.0 to about 0.5.
  **Done when:** the new value is in `G1_config.yaml` and G6-IMU passes on the gantry with it.

### GEAR on the robot

- [ ] GEAR's robot mode sends waist pitch (motor 14) kd 5 − 10 = −5 (`decoupled_wbc` `configs.py:64-66`, in the pinned SIMPLE image); `adapters/gear_wbc.py` forwards it and the bridge clips it to 0 (`BridgeCore::checkMotorCmd_`). **Done when:** the intended robot kd is known and `/robot_cmd` carries it for motor 14, checked with `ros2 topic echo /robot_cmd`.
- [ ] GEAR waits forever for Dex3 state on a G1 without hands: `with_hands` defaults to True (`configs.py:108`); neither `g1_stack/nodes/gear_controller.py` nor the commander workspace passes `--no-with-hands`, and robot-mode `calibrate_hands` blocks with no timeout. **Done when:** a hand-less G1 run reaches "GEAR -> /robot_cmd at 50 Hz".

- [ ] Dex3 finger gains: GEAR's hand sender (`decoupled_wbc` `command_sender.py:130-133`, forwarded by `adapters/gear_hands.py`) sends kp 2/1, kd 0.5/0.2; SIMPLE trains and evaluates with kp 5/2.5, kd 1 (`G1Sonic.apply_action`). A bridge try of psi0 `g1-xmovepick` (g1-pick-smoke ep 0) failed the grasp with GEAR's gains and succeeded in-process. **Done when:** the gains the real Dex3 needs are measured on the robot and the sim or the sender matches them.
- [ ] Stale controller state after a `/lowstate` gap: GEAR waits in `observe()` with no timeout and resumes with its old history; the psi0 loop node keeps the last `rt/lowstate` sample with no age check (`humanoid-locoman-vla`). `amo_controller` resets its AMO state when `/lowstate` returns. The commander's Arm gate covers GEAR and psi0 until then.
  **Done when:** GEAR and the psi0 loop node each exit or reset their policy state after a gap, and a `fake_g1 /fake_g1/pause` test shows it.
- [ ] Robot rehearsal on the real-robot branch, after both items above: the full G1 path (workspace `psi0` with a real-robot checkpoint → `psi0_gear_loop` → GEAR robot mode → G1_bridge) against `robot_sim` instead of the G1. Needs `robot_sim` to publish `rt/secondary_imu` (its motion switcher already answers "no mode"), the workspace's camera host and DDS interface from the commander's mode, and the multicast patch on `lo` for the loop node. **Done when:** a rehearsal from the page reaches GEAR's loop and moves `robot_sim` through the loop node.

### Gantry acceptance

- [ ] Run the post-PR #7 acceptance test on the gantry: `docs/estop.md`, "Gantry acceptance, after PR #7". Then switch the robot's bridge to that build.
  **Done when:** rows 1–8 pass, the results replace the table in `docs/estop.md`, and the robot runs the `main` build.

### Link loss

- [ ] Jetson link watcher: a process on the Jetson freezes the robot (`hold`, `docs/estop.md`) when the link to the bridge on the lab PC drops, Ethernet or WiFi. It must act within 0.4 s: the motors go passive 0.4 s after `/lowcmd` stops (G0), so a link drop today drops a standing robot.
  **Done when:** on the gantry, armed, a pulled Ethernet cable and a dropped WiFi link each leave the robot holding its pose until a reset, and the watcher sends nothing while the bridge runs or after a normal disarm.

- [ ] Measure on the gantry what Unitree's motion service does when it takes over `/lowcmd` while the bridge is latched `other_lowcmd` (damp frames keep going, `docs/estop.md`).
  **Done when:** the result is in `docs/estop.md`, and the `other_lowcmd` rule (keep damp vs go silent) is confirmed or changed.

- [ ] Check on the G1 that `LowState.tick` restarts at boot: `/robot_link` tells a reboot from a link drop by it.
  **Done when:** one reboot on the gantry shows `RESTARTED` and one pulled cable shows `BACK … no_restart`.

### Bugs found by reading the code

- [ ] `fixed_goals` drops the walk command to 0 in one tick: the stop phase of `drive` passes zeros to `frames`. With `--ramp 0` it never returns.
  **Done when:** `test_fixed_goals.py` checks that `navigate_cmd` falls over `--ramp` seconds and that `drive` returns with `ramp=0`, and `pytest robot_stacks/g1/g1_stack/tests/nodes/test_fixed_goals.py` passes.
- [ ] `/start_control` while ARMED inside a `/robot_cmd` stream keeps the stream's controller for the arm ramp: `armControl_` calls `endStream_` only for limp. `docs/low-level-controllers.md` says Arm runs `motor_pd`.
  **Done when:** `drive_controllers.py` checks that `/start_control` inside a `bridge_pd` stream puts `motor_pd` on `/low_level_controller`, and `tools/test.sh --docker --controllers` passes.
- [ ] X2: no state handler writes `last_state_time_`, so a latch more than 1.2 s after bridge start logs `No /lowstate` and shows `silent` at once. The damping timer still sends.
  **Done when:** `grep -c last_state_time_ bridge/robot_bridge/src/X2_bridge.cpp` is not 0 and the X2 build of README § 1 passes.
- [ ] `robot_bridge/CMakeLists.txt` sets `default_build_type "Release"` and nothing reads it, so `tools/build.sh` sets no build type. Choose one; check it on the gantry before the robot runs it.
  **Done when:** `grep -n default_build_type bridge/robot_bridge/CMakeLists.txt` prints nothing, and `grep CMAKE_BUILD_TYPE: <ws>/build/robot_bridge/CMakeCache.txt` shows the chosen type after `tools/build.sh`.
- [ ] Wrong log and reply texts: both Dex3 "no hand_* parameters" texts also appear for invalid ones; "Tracking frame not finite" also covers a failed T1 ankle map; "Must be 0 or 1" although all of [0, 1] passes.
  **Done when:** `grep -nE 'the config has no hand_|No Dex3 hand parameters in this config|Tracking frame not finite|Must be 0 or 1' bridge/robot_bridge/src/*.cpp` prints nothing and `tools/test.sh --docker` passes.
- [ ] Two checks cannot fail: `drive_t1.py` "an idle gamepad stays connected" sleeps without a spin; `g1_camera/tests/test_isolated.py` blocks imports with `find_module`, which Python 3.12 ignores.
  **Done when:** `grep -n 'time\.sleep' bridge/robot_bridge/tests/integration/drive_t1.py` and `grep -n find_module robot_stacks/g1/g1_camera/tests/test_isolated.py` print nothing, and `tools/test.sh --docker --unit --t1` passes.

### Upstream fixes — one branch each

- [ ] `fix/config-keymaps`: the keymap headers in `params/*.yaml` are corrected here: each key names its handler, `robot_client.py` or the bridge. Still to send upstream. **Done when:** the PR is open.

### Cleanups

- [ ] Fold `robot_stacks/sim/robot_sim/tests/integration/sim_harness.py` into the bridge's `harness.py`: it is a 45-line subset (`Checks`, `ros_node`) with another PASS/FAIL line format. `drive_sim.py`, `drive_sim_t1.py` and `drive_amo_sim.py` import `harness` instead; their `run_sim_*.sh` put `$REPO/bridge/robot_bridge/tests/integration` on `PYTHONPATH`, as `run_sim_watch_test.sh` does. Check nothing parses the old line format first.
  `run_sim_amo_test.sh` is not a `tools/test.sh` stage: run it by hand (psi0 venv, mujoco).
  **Done when:** `sim_harness.py` is gone, `grep -rn sim_harness .` prints nothing, `tools/test.sh --sim` passes sim, sim-t1 and sim-watch, and `robot_stacks/sim/robot_sim/tests/integration/run_sim_amo_test.sh` passes.
- [ ] Delete unused code in `robot_stacks`: `FakeChannelSubscriber` (`g1_stack/joints/fake.py`), `ZeroJointSource` (`joints/sources.py`), `GoalPublisher.endpoint`, `gear/goal.py` `describe` with its test, the second `self.reach_limited = False` in `teleop_remote._jog`, and `NUM_SLOTS` (`robot_sim/robots/go2.py`).
  **Done when:** `grep -rnE 'FakeChannelSubscriber|NUM_SLOTS|ZeroJointSource|def endpoint|def describe|^ +self\.reach_limited = False' --include=*.py robot_stacks` prints nothing and `pytest` passes.
- [ ] Dedup the wait for another `/lowcmd` sender: `G1_bridge.cpp`, `H1_bridge.cpp`, `H1_2_bridge.cpp` and `Go2_bridge.cpp` each repeat the 1 s settle sleep, the wait loop and their own `checkExternalPublisher_`; `X2_bridge.cpp` holds a fifth copy of the check. Only the log hint differs. Move the check and the loop into `BridgeCore`, with the hint as an argument.
  **Done when:** `grep -l 'Bridge::checkExternalPublisher_' bridge/robot_bridge/src/*.cpp` prints nothing and `tools/test.sh --docker` passes.
- [ ] Shrink `bridge/robot_bridge/params/T1_config_impedance.yaml` to the impedance keys. Today it is a 366-line copy of `T1_config.yaml`, and only about 12 lines differ, so a joint limit changed in one file misses the other. Load it after `T1_config.yaml` as a second params file, and hash both into `sources.params_sha1`.
  **Done when:** `grep -c '_joint:' bridge/robot_bridge/params/T1_config_impedance.yaml` prints 0 (47 today) and `tools/test.sh --docker` passes.
- [ ] Delete the dead H1 remote path: `H1Bridge::wireless_callback` (`H1_bridge.cpp:77`), its commented-out subscription (`H1_bridge.cpp:18-19`) and their declarations (`H1_bridge.hpp:48,57`). Nothing subscribes to `/wirelesscontroller` on the H1, so its L2 + UP + LEFT branch never runs. Delete `BridgeCore::readyPositionControl_` and `zeroPositionControl_` with it: that callback is their only caller. Check DFKI's upstream first: `bridge/` is upstream-bound.
  **Done when:** `grep -nE 'wireless_callback|remoteControlSubscriber_' bridge/robot_bridge/src/H1_bridge.cpp bridge/robot_bridge/include/H1_bridge.hpp` and `git grep -nE '(ready|zero)PositionControl_\(\)' -- bridge` print nothing, and `tools/test.sh --docker` passes.
- [ ] Delete dead code in the bridge: the `torqueControl_` member and its `if` branches in H1, H1_2 and X2 (keep each `else` body, and keep the load refusal of `true` with a local variable); the repeated `cmdParams_.resize` block in five constructors; `publishLowCommandOLD_`, the `joy.hpp` includes; `WirelessKey_H1_2`, a copy of `estop::Key` (first use `estop::KEY_L2`, `estop::KEY_UP` and `estop::KEY_LEFT` in `H1_2Bridge::wireless_callback`: its L2 + UP + LEFT stop is live); the `receivedCmd_` flag, which every arm sets (drop only the flag from the three `if_parallel_joint` conditions, keep their branches); the unread `robot_name` in three nodes; the `rosbag2_cpp`, `rosidl_default_generators` and `member_of_group` lines of `robot_bridge`; `TestSignal.msg` and the commented code around it. Check DFKI's upstream first.
  **Done when:** `git grep -nE 'torqueControl_|publishLowCommandOLD_|WirelessKey_H1_2|msg/joy\.hpp|receivedCmd_|rosbag2|rosidl_default_generators|member_of_group|TestSignal|test_signal' -- bridge/robot_bridge`, `grep -n TestSignal bridge/bridge_interface/CMakeLists.txt`, `grep -l 'cmdParams_\.resize' bridge/robot_bridge/src/*_bridge.cpp` and `grep -n robot_name bridge/robot_bridge/src/{g1,h1,x2}_node.cpp` print nothing, `grep -c estop::KEY_LEFT bridge/robot_bridge/src/H1_2_bridge.cpp` is not 0, and `tools/test.sh --docker` passes.
- [ ] Share the G1, T1 and Go2 copies of the arm ramp, the stop-frame loop and the other-publisher watch as `BridgeCore` helpers.
  **Done when:** `grep -lE 'Gate 2 ramps from lastCommand_|A re-arm interpolates from lastCommand_|estop::faultOnset' bridge/robot_bridge/src/{G1,T1,Go2}_bridge.cpp` prints nothing and `tools/test.sh --docker` passes.
- [ ] One `runBridge<Bridge>()` in `node_common.hpp` for the same `main` in `g1_node.cpp`, `go2_node.cpp` and `t1_node.cpp`.
  **Done when:** `grep -l refuseParameterChanges bridge/robot_bridge/src/*_node.cpp` prints nothing and `tools/test.sh --docker` passes.
- [ ] Slim `X2_bridge.cpp`: `initControl_` copies the base, the position window copies `gates::pdWindow`, and the freshness checks, joint handlers and latched services repeat per group. `dampingKd_` copies `joints_[i].damp_kd`.
  **Done when:** `grep -c 'ready_q_\[i\]' bridge/robot_bridge/src/X2_bridge.cpp` prints 0, `grep -c 'ddq = 0.0'` on it prints 1, `grep -rn dampingKd_ bridge/robot_bridge` prints nothing, and the X2 build of README § 1 passes.
- [ ] Dedup the Python client: one motor loop for `pack_robot_cmd` and `pack_hand_cmd`, one service call helper and one X2 joint handler in `robot_client.py`; delete its unused `WirelessController as JoyMsg` imports and `_angular_acceleration`.
  **Done when:** `grep -c wait_for_service bridge/robot_bridge/robot_bridge/robot_client.py` prints 1, `grep -c 'must have equal length' bridge/robot_bridge/robot_bridge/cmd_client.py` prints 1, `grep -nE '_angular_acceleration|WirelessController as JoyMsg' bridge/robot_bridge/robot_bridge/robot_client.py` prints nothing, and `tools/test.sh --docker` passes.
- [ ] Move the repeats of the integration tests into `harness.py` and `harness.sh`: the params YAML loader, the latched QoS, `Checks` in `check_*.py`, bridge stop and hand-up waits; use `RobotCmdClient.ready_position_control` in the drivers.
  **Done when:** `grep -nE 'safe_load\(.*\)\["robot_bridge"\]' bridge/robot_bridge/tests/integration/*.py` prints only `harness.py`, `grep -l TRANSIENT_LOCAL bridge/robot_bridge/tests/integration/drive_*.py`, `grep -n '"/ready_position_control"' bridge/robot_bridge/tests/integration/drive_*.py`, `grep -l 'check(s) failed' bridge/robot_bridge/tests/integration/check_*.py` and `grep -nE 'hand path did not load|setsid ros2 run' bridge/robot_bridge/tests/integration/run_*.sh` print nothing, and `tools/test.sh --docker` passes.
- [ ] Move the shared motor-copy loop and `filter` of `robot_sim/robots/g1.py` and `go2.py` into `unitree.Wire`.
  **Done when:** `grep -l 'def filter' robot_stacks/sim/robot_sim/robot_sim/robots/{g1,go2}.py` prints nothing, `grep -l 'cmd.mode\[i\]' robot_stacks/sim/robot_sim/robot_sim/robots/{g1,go2}.py` prints nothing, and `pytest` passes.
