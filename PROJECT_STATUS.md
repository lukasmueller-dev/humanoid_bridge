# Project Status — humanoid_bridge

> One per repo. The *current* picture: goal, architecture, decisions, open
> questions. Finished work is removed; git history is the log.

_Last updated: 2026-11-25 · bridge-overlay job_

## Goal

The lab's robot stack for Unitree (G1, H1, H1_2), Booster (T1) and AgiBot (X2) humanoids and the
Unitree Go2 quadruped, in two layers, so the bridge layer can go back to DFKI as PRs while the per-robot
deploy layers stay independent of it.

## Architecture

```
bridge/           upstream-bound: bridge_interface (msgs, srvs), robot_bridge (C++ + Python client),
                  low_level_controller (plugin interface of the per-tick controllers)
robot_stacks/     per-robot deploy layers; g1/ holds g1_stack, g1_camera and g1_link_watch; sim/robot_sim: the MuJoCo sim of G1, T1 and Go2
scripts/          environment setup, sourced not run; real/ holds a robot check you run
tools/            build, test and bring-up helpers, run not sourced
thirdparty/       vendored unitree_ros2, booster_ros2_interface, aimdk_msgs
```

Fork of `DFKI-SAIROL/humanoid_bridge`. `bridge/` imports nothing from
`robot_stacks/`; that one-way rule keeps either layer a `git subtree split`.

Deploy layers split by *owner*, not file type: code bound for a different
machine or a different Python floor is its own package.

## Key decisions

_One line each, dated, with a pointer (commit or PR)._

- 2026-09-09: Two layers, `bridge/` and `robot_stacks/<robot>/`, one-way dependency — commit `chore: restructure into bridge/ and robot_stacks/ layers`
- 2026-09-09: `robot_bridge_py` → `robot_bridge`; divergence from upstream paths accepted over deferring the rename — same commit
- 2026-09-09: Packaging metadata stays in `setup.py`; `pyproject.toml` is tool config only, because system setuptools is 59.6 and PEP 621 needs ≥61 — same commit
- 2026-09-09: Jetson-bound code stays its own package `g1_camera`, a sibling of `g1_stack` under `robot_stacks/g1/`: the package boundary makes the isolation structural rather than a convention a test has to defend, and it is shallower than folding it in — commit `refactor(g1_stack)`
- 2026-09-10: Dex3 hands get their own bridge path — two per-side topics, own enable, own 100 Hz timer — rather than joining the 29-joint body vector, because the hands are a separate device with their own state topic and rate; `docs/hands_path.md`
- 2026-09-10: a hand release is limp (`kp = kd = 0`), deliberately unlike the body's hold-last-pose, because a hand here holds nothing critical and limp cannot cook a stalled finger — same doc
- 2026-09-10: `adapters/gear_hands.py` is a pass-through, not a remap: GEAR's `HandCommandSender` already takes DDS order, and the goal-order remap belongs in `g1_stack.gear.goal.hand_from_pose` where the goal order is defined — same doc
- 2026-09-10: `BridgeCore::checkMotorCmd_` uses `std::abs`, not the original's unqualified `abs`, which resolved to the integer overload and truncated any |value| < 1 to 0. The body path's "unreasonably large" guard was much weaker than it read; this is a behaviour change on the body path — commit `27f93c9`
- 2026-09-10: build and test are scripts, not doc paragraphs: `tools/` holds executables, `scripts/` stays sourced-only. Build deps that rosdep cannot pull now live here rather than only in the consumer repo's Dockerfile — commit `chore: make the fork buildable and testable on a fresh host`
- 2026-09-10: `fake_dex3.py`'s `--stale-after`/`--hot-after` clocks start at the first `/dex3/left/cmd`, not process start, so the documented 3.0-4.0 window means what the prose always claimed — commit `fix bug found in first manual test`
- 2026-10-19: every body stop goes through one latch: operator e-stops `damp` (`kp=0, kd=8`) and `hold` (measured pose), both latched until `/estop_reset`; `/stop_control` holds without a latch; faults latch. Replaces `/lowcmd` silence after a stop — `docs/estop.md`
- 2026-10-20: the bridge is UI-free; the G1 web page moved to `SiweiJu/g1_web_commander` (it was `bridge/robot_console`, robot-generic and upstream-bound: no longer); contract: the ROS graph, `bridge_interface` types, `robot_bridge.cmd_client` — removal commit on `g1-web-interface`
- 2026-10-19: G1 remote keys come from `/lowstate.wireless_remote`, not `/wirelesscontroller`, which sends nothing in debug mode; e-stop combos `R1+R2` damp, `L1+R1` hold (swapped 2026-10-23, PR #32) — `docs/estop.md`
- 2026-10-20: the bridge holds one robot envelope for every model (range clamp, speed limit, gains, speed trip); model-specific shaping lives in each model's adapter node — `docs/psi0_gates.md`
- 2026-10-30: the speed trip is per joint: `dq_trip` trips on measured dq (absent = `dq_limit`), `dq_limit` only clamps commands; T1 and Go2 trip at max(`dq_limit`, 1.25 × model velocity), G1 unchanged — `docs/estop.md`
- 2026-10-30: `dq_trip` can be overridden per joint at bridge start from a second params file (`override.<joint>.<key>`, keys in one constant, cap 2 × `dq_limit`, base kept beside it); run-time changes (they break the read-only rule of PR #23) and a plain merged second file (base and override indistinguishable, any key open) rejected — `docs/estop.md` § Overrides
- 2026-11-02: the bridge publishes `sources.build_commit|build_time|params_file|params_sha1` as read-only parameters with no C++ change: `tools/build.sh` writes `install/bridge-build.stamp`, `robot-bringup.sh` passes `-p sources.*` (double-quoted: a hash like `12e4567` parses as a float) — feature `sources`, PR `agent(sources-params)`
- 2026-11-25: `robot-bringup.sh --overlay <file>` adds a params file between `--params` and `--override` with any key under `robot_bridge.ros__parameters` open; robot_web_commander (`config-tab`) refuses the safety keys, the script checks only that shape; `sources.overlay_file|overlay_sha1` name it — PR `agent(bridge-overlay)`
- 2026-11-06: `/active_gains` (`bridge_interface/ActiveGains`, transient-local, 2 Hz and on a source change) shows kp, kd, source per joint; ramps show the tick's value, hold frames and DISARMED the joint's, so `hold` reads `config` or `override` — feature b3-gains, PR from `gains-bridge`
- 2026-11-02: `kp` and `kd` are override keys too; the cap is the joint's limb gain range (`lower|upper_limbs_kp|kd_min|max`), the base not exempt — `docs/estop.md` § Overrides
- 2026-11-01: the damp kd is per joint: `<joint>.damp_kd` (finite, >= 0), absent = `estop.damp_kd`; T1 head kd and damp_kd 0.5 are first values, tuned on the robot — `docs/estop.md` § Stop frames
- 2026-10-20: G1 arming needs the remote's header; a latch goes silent 1.2 s after `/lowstate` stops, so a restarted robot gets no old frames — `docs/estop.md`
- 2026-10-22: upstream syncs land as merge commits, never rebase or squash, so upstream commit IDs stay and later syncs and upstream PRs stay simple — PR "Merge DFKI-SAIROL/humanoid_bridge main"
- 2026-10-22: `BridgeCore::checkState_` calls upstream's virtual `checkStateFreshness_` for state loss; the X2 overrides it, the G1 path is unchanged — same PR
- 2026-10-22: another `/lowcmd` sender while ARMED latches damp (`other_lowcmd`) and the bridge keeps sending damp frames, not silence: silence would hand the robot to an unknown sender and disable the remote e-stop combos; revisit after the gantry measurement (roadmap) — PR "fix(bridge): latch damp when another program sends /lowcmd (B11b)"
- 2026-10-22: start_control, ready and zero services exist only after the bridge's start-up waits; e-stop, stop and reset exist at once — PR #10 (X3)
- 2026-10-22: Ready and Zero count as arming: they run the remote and `/lowcmd` checks — PR #13 (B2)
- 2026-10-22: safety timers run on the steady clock; message headers keep wall time — PR #16 (B5)
- 2026-10-22: G1 `estop.require_remote` defaults to true; turn it off only in a sim-only params file — PR #26 (B11a)
- 2026-10-22: parameters are read-only at run time; `start_control` refuses `default_kp`/`default_kd` — PRs #23, #22 (B11d, B11c)
- 2026-10-22: a clean shutdown while ARMED latches damp (`shutdown`) and sends it for 1 s — PR #25 (B9)
- 2026-10-22: the gate is `tools/test.sh --docker`; a stage that skips exits 2 unless `--allow-skip` — PR "chore: bridge codebase health" (BT12, BT1)
- 2026-10-22: `camera_server` binds `--bind`, default the Jetson's 192.168.123.164, never 0.0.0.0 — same PR (B12b)
- 2026-10-24: G1 `/robot_link` tells a link drop (`BACK … no_restart`, tick moved on) from a reboot (`RESTARTED`); after `RESTARTED` arming and `/estop_reset` stay refused until a new bridge (bring-up releases) — `docs/estop.md` § Robot link, PR #36
- 2026-10-25: `g1_sim` became `robot_sim` (`--robot g1|t1|go2`): one physics, one module per robot at its vendor topics; inputs `/robot_sim/*`, buttons by name — `robot_stacks/sim/robot_sim/README.md`, multi-robot track (g1_web_commander `docs/multi-robot.md`)
- 2026-10-24: `g1_sim` motors go passive 0.4 s after the last `/lowcmd`, as the G1 (G0); its reboot starts a fake motion service that unitree_sdk2py releases — `robot_stacks/sim/robot_sim/README.md`, PR #36
- 2026-10-24: Ready (`/ready_position_control`) also ramps each Dex3 hand with fresh state to `hand_ready_q` (open) and holds it; a hand failure never blocks the body; arming stays body-only — `docs/hands_path.md`, PR from `feat-hands-ready-pos`
- 2026-10-22: the G1 sim is an own MuJoCo node `g1_sim` on mjlab `g1.xml`, not GEAR's `base_sim` (needs rclpy the SIMPLE image lacks, no remote header, `mode_machine` 0, other model) — `robot_stacks/sim/robot_sim/README.md`
- 2026-10-30: the 1 kHz tick runs a `pluginlib` low-level controller a policy picks per `/robot_cmd` stream (`RobotCmd.controller`, gated by `controllers_allowed`); `motor_pd` and `bridge_pd` ship, colleagues add plugins — `docs/low-level-controllers.md`, PR from `low-level-controllers`
- 2026-11-01: `/limp_control` arms G1, T1, Go2 into kp, kd, tau 0 (ramp over `duration`), e-stop active; `/robot_cmd` is dropped in limp, `start_control`, Ready or Zero leave it; not on H1, H1_2 (no Gate 4: q does not follow the hand) — `docs/estop.md` § States, PR from `limp-control`
- 2026-09-09: `examples/` sits inside `robot_bridge`, the package it demonstrates, so a subtree split of `bridge/` carries it; excluded from lint as vendored upstream code — same commit
- 2026-11-01: T1 leg limits in `T1_config.yaml` are Siwei's measured stops, not the old ones: ankle pitch -0.87..0.35, where the old 0.855 lies 0.5 rad past the measured stop — `6806406` on `t1-parallel-ankle` (#61)
- 2026-11-01: `main` takes only the T1 ankle mapping; the T1 examples move to robots_web_commander `workspaces/scratch/` (#59), the joint-response tools stay on `t1-parallel-ankle` (#61, closed without a merge) until Siwei decides — PR from `t1-ankle-core`
- 2026-11-01: the T1 ankle kinematics twin lives in `robot_sim/t1_parallel_ankle.py` (the sim needs it, `scripts/real/` is not installed); the check script imports it from there. The sim shares the bridge's formula: it cannot check the real crank order or sign — PR from `sim-t1-parallel-ankle`
- 2026-11-17: `g1_link_watch` on the G1's Jetson holds the robot when the bridge's `/lowcmd` stops for 0.1 s after kp > 0 frames; its `rt/lowcmd` writer exists only while it sends; sim-tested, the gantry test is open — `docs/estop.md` § Jetson link watcher, PR from `link-watcher`
- 2026-11-17: G1 remote teleop lives in `g1_stack`, beside AMO: `nodes.teleop_remote`, its right-arm IK `ik.arm`, `nodes.record_lowstate`, with no psi0 or locoman import; the commander's Teleop tab starts them — feature shared-teleop, PR from `shared-teleop`
- 2026-11-19: T1 parallel ankle has two laws, `parallel_ankle_law: torque` (default, `T1_config.yaml`) and `impedance` (`--overlay T1_overlay_impedance.yaml`, Lutz et al. impedance transfer: crank q_m*, kp/kd = diag(Kp_m, Kd_m), off-diagonal terms as torque, refreshed at `parallel_ankle_update_hz` 100, torque-law fallback when min eig(Kp_m) <= 1e-3); port of loco-mujoco-t1 `parallel_act/impedance_transfer.py`, unit-tested against it in `tests/test_t1_parallel_ankle.cpp`; the overlay passes the `--overlay` check in `tools/tests/test_robot_bringup.py`; experimental, closed loop on the robot or the sim is untested
- 2026-12-09: no roadmap file; the vibe queue is the only backlog.

## Open questions

- Does `robot_stacks/g1/` stay in this repo or become its own? DFKI's call, deferred.
- Dex3 left/right read order: which half of the 14-vector is which hand, and which motor index is which finger. Dex3 is mounted on the lab G1 (2026-10-20) and sends state; not yet checked. `dex3_probe` read mode answers it.
- Remote lost while the G1 is armed: damp, hold, or only a warning? — `docs/estop.md`
- Self-collision: no gate; the joint ranges let an arm reach the head — `docs/psi0_gates.md`
