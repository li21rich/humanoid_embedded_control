# Ways to run the hardware

Everything you can run, grouped by what it's for. Each entry gives the command,
what moves, which drive mode it runs in, and how it stops.

Commands assume `source ~/Code/wisco_ws/install/setup.bash`. `arm ...` is short
for `ros2 run wisco_ethercat_ros2_hw arm ...`. Any `arm` command takes `--sim`
to run on the simulated arm instead.

**Contents**
1. [Drive modes (the bottom layer)](#1-drive-modes-the-bottom-layer)
2. [Launches](#2-launches)
3. [Moving the arm: poses and demos](#3-moving-the-arm-poses-and-demos)
4. [Compliant / hand-guided](#4-compliant--hand-guided)
5. [Streaming from another program (Orin API)](#5-streaming-from-another-program-orin-api)
6. [Watching without moving](#6-watching-without-moving)
7. [Zeroing and references](#7-zeroing-and-references)
8. [Calibration stages](#8-calibration-stages)
9. [Single-joint bench (test_bench)](#9-single-joint-bench-test_bench)
10. [Offline tools](#10-offline-tools)
11. [Which one do I want?](#11-which-one-do-i-want)

---

## 1. Drive modes (the bottom layer)

Every higher-level command ends up in one of these CiA402 modes (0x6060).

| Mode | Name | Who computes torque | Used by |
|---|---|---|---|
| 8 | **CSP**, cyclic position | Drive's own position loop. We add gravity/friction feedforward in 0x60B2 and velocity feedforward in 0x60B1. | Arm "Mode P": goto, rest, wave, holds, most calibration |
| 10 | **CST**, cyclic torque | Us. The ArmController computes τ every cycle and sends it in 0x6071. | Arm "Mode T": float, impedance, fallback. Bench `effort`. |
| 9 | **CSV**, cyclic velocity | Drive's velocity loop | Bench `velocity`, `bringup_check.py` |
| 5 | **PVT / MIT** | Drive: τ = kp·Δp + kd·Δv + τ_ff | Arm Mode T with `mit:=true` (impedance held at rest, arm01, 2026-11-27). Bench `mit` (checked on arm01 J5, 2026-11-27) |
| 1 | **PP**, profile position | Drive plans a trapezoidal move | `pp_test` only |

Not used: PV (3, drive-planned velocity ramp), Homing (6, sets the drive's own
zero; ours live in `calibration.yaml`).

**Arm Mode P vs Mode T.** The ArmController switches each drive between CSP and
CST while running:

- **Mode P (CSP):** stiff. Position target plus gravity feedforward. Used to *go somewhere and stay*.
- **Mode T (CST):** compliant. τ = Kp(q_d − q) + Kd(qd_d − qd) + g(q) + friction + τ_ff. Used when you want to *push the arm by hand*.
- **Friction (both modes):** (coulomb + coulomb_per_nm_gravity × |g|) × tanh(v / 0.02) + viscous × v, from the calibration's `friction:` block. v is the target velocity in Mode P and the measured one in Mode T, so a hold gets none. The |g| term (payload included) is the gearbox friction growing with load (2026-11-30).
- **Mode T with `mit:=true` (MIT, mode 5):** the same law, but the drive runs the
  Kp/Kd part at its own rate. We send q_d, qd_d, Kp, Kd and g + friction + τ_ff.
  Everything that uses Mode T (float, impedance, `~/joint_torque`, the fallback)
  gets it without changes. See [MIT sessions](#mit-sessions-mittrue) below.

**Safety behavior that applies everywhere in the arm:**
- No command for 50 ms: hold the current pose in CSP with gravity feedforward.
- A drive leaves OPERATION_ENABLED (fault, quick stop): fallback, i.e. gravity comp plus damping in CST.
- Soft limits, keep-out zones, velocity and torque clamps are enforced in the RT loop, whatever sent the command.
- **Soft-limit walls (Mode T):** past a soft limit the torque is pushed back by a spring
  of 10 × `max_torque` per rad, plus damping: about 200 Nm/rad on J2, 150 on the elbow,
  40 on J6/J7. It is computed on the PC, a few ms behind the arm, so it is kept soft. A
  firm push sinks 2–3° into it (J2 reached 0.3°, 0.4° short of its hard stop) without
  chatter. The earlier 80 × wall rattled at ~25 Hz in MIT and grew into an 8 rad/s bounce
  in CST (2026-11-27).
- **Hard pulls against a CSP hold** can trip every drive at once (regen on the drive
  supply, most likely): all 8 drop off the bus and the arm goes limp. Recover by
  restoring power, stopping the dead launch, then relaunching.

---

## 2. Launches

### arm01 (the 7-DOF arm)

```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py
```

Brings up EtherCAT and the ArmController at 250 Hz, with the newest calibration.
By default **motors are not enabled** (`enable_motion:=false`): you get feedback only.

**Current hardware (2026-11-28): 7 drives, no gripper.** The temporary gripper and its
X4-10 (bus position 7) are off the ring and the PLA rod is back on the J7 flange. The
`gripper:` block in `arm01.yaml` is commented out, so the launch expects 7 drives in OP,
the gripper joint is mocked, and arm_stack has no J8 and no park. Use calibration v18
(the rod fit) with `calib_version:=18`. v20 fits the gripper and is wrong for the rod.
When the gripper comes back, uncomment the block and re-stamp v18 and v20.

| Argument | Default | Effect |
|---|---|---|
| `enable_motion` | `false` | `true` enables the drives and holds position |
| `go_to_rest` | `true` | With `enable_motion:=true`, first runs `arm rest` (slow move to the hanging pose) |
| `use_mock_hardware` | `false` | `true` runs with no bus (mock_components) |
| `mit` | `false` | `true` runs Mode T in drive MIT mode (5), see below |
| `calibration_file` | newest version | Load a specific calibration |
| `calib_version` | newest | Load version N of `config/calib/arm01` (e.g. `calib_version:=18`). Give every `arm` command in that session `--calib-version N` too: a command whose calibration differs from the controller's refuses to run. The startup rest gets it automatically. |
| `update_rate` | `250` | **Leave it.** 1 kHz makes RMD-X drives randomly ignore RxPDO. |

Common forms:

```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true
```
```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true go_to_rest:=false
```
```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py use_mock_hardware:=true
```

**Drive faults** (the `arm guard` the launch starts with `enable_motion:=true`): when a
drive faults, the controller holds the other joints and the faulted one goes limp. The
guard then resets that drive once (`~/reset_faults`, the 0x6040 fault-reset bit; only
drives in FAULT get it), and once every drive is enabled again (the controller holds the
re-enabled joint where it is) it runs `arm rest --rt-clamp` (gravity feedforward, RT
clamps, the payload kept). The launch output shows `[arm guard]` lines for each step.
- It arms only after every drive has been enabled for 2 s, so the launch's own enabling
  is never taken for a fault.
- If the drive does not come back within 3 s (overheated, a hardware fault), the other
  joints keep holding and it says so. Support the arm, then stop the launch (the arm goes
  limp) and power-cycle the drives.
- A second fault within 60 s of a recovery is not reset again.
- The rest move takes the usual rest path; nothing checks for obstacles on the way.
- `arm reset-faults` does the reset by hand (no rest move).

The fault reset needs a launch built after 2026-11-30 (the drives get a `reset_fault`
command interface). Before that, a faulted drive could only be cleared by stopping the
launch and power-cycling the drives.

**Running on an older calibration** (e.g. v18, the bare arm + PLA rod fit, while the
gripper is off):

**Hardware repeatability (Lucas's gauge for Arms v2)** runs in CSP. The drives servo
each joint onto its output encoder, so our gravity model, spring and friction help are
not in the result. What is left is the hardware: encoder resolution, structure and
bearing compliance, anything between the encoder and the link, thermal drift and the
drive's own loop. No gravity refit is needed: in CSP the model is only a feedforward,
and the drive's loop settles on the target either way. Use a launch without
`mit:=true`, so the CSP torque cap reaches the drives:

```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true calib_version:=18
```
```bash
ros2 run wisco_ethercat_ros2_hw arm repeat --calib-version 18 --indicators --approach both
```
```bash
ros2 run wisco_ethercat_ros2_hw arm repeat --calib-version 18 --indicators --approach both --payload 2.27@0,0,-S
```

Give `--payload` in CSP as well. The CSP torque cap is |feedforward| + `csp_torque_margin_nm`,
which is only 2 Nm on J6 and J7. Without the load in the feedforward, J7 needs up to
2.1 Nm (r = 10 cm) and would sit on the cap. The startup rest without it is fine: the load
adds ≤ 1.1 Nm on any joint between rest and home. `--mode T` measures the same thing
through MIT, which includes our control.

The second run is with the 5 lb barbell weights clamped on the rod. S is the distance
in metres from the rod tip (tool0) back to the weights' centre, along the rod.
r = 0.163 − S is their distance from J7's axis. The static gravity load over the whole
`repeat` path (rest, home, the 5 ISO poses, ±3° approaches, v18 model) is:

| r from J7 axis | J1 / J2 (procedure clamp 12) | J7 wrist_yaw (procedure clamp 2.5, rated 4) |
|---|---|---|
| 6 cm | 10.5 / 11.1 Nm | 1.3 Nm |
| 10 cm | 11.2 / 11.5 Nm | 2.1 Nm |
| 12 cm | 11.6 / 11.7 Nm | 2.5 Nm, over the procedure clamp |
| 16.3 cm (tip) | 12.4 / 12.3 Nm, over | 3.4 Nm, over |

Every joint stays under its RT clamp (the Mode T limit) at every r. Clamp the weights
at r ≤ 10 cm to stay under the procedure clamps as well. These are pose torques only;
other poses (`arm payload`, float) can load J1–J3 more.

**Refitting gravity for a new rod** (tool fit on top of v18: the arm's link fits stay,
and only the mass and COM the rod adds to link7 are fitted, bounded at ≥ 0). Run it on a
launch without `mit:=true`, so the CSP torque clamps reach the drives. It is the same shape
as the v19 gripper fit (24 fit + 8 held-out poses). It writes v21 only if it passes, or with
`--force`:

```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true calib_version:=18
```
```bash
ros2 run wisco_ethercat_ros2_hw arm gravity --calib-version 18 --fit-tool --fit-poses 24 --test-poses 8
```

The run is saved in `~/arm_logs/gravity_*.yaml` either way; `--from-data` refits it
without moving.

A stage that passes on a pinned calibration builds on that version (not the newest) and
numbers the result after the newest. For example, a gravity refit on v18 writes v21 with
v18's fit plus the new one, and stage `gravity on v18`. v21 is then the newest, so a
launch without `calib_version` loads it. The launch still refuses a version whose
`joint_config_hash` is not the current `arm01.yaml`'s. v18 was re-stamped on 2026-11-28;
its zeros, limits, directions and friction are the same as v20's. While v18 is in
use, re-stamp it along with v20 after any `arm01.yaml` edit.
`autocal`, `commission`, `reference`, `rig` and `all` refuse `--calib-version`.

With a **relative** reference (from `arm reference`), the controller only
holds position. It rejects motion commands and has no CAD gravity model.

#### MIT sessions (`mit:=true`)

```bash
ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true mit:=true
```

Mode T runs in drive mode 5 instead of CST. Mode P (CSP) is unchanged apart from
the torque cap.

- **Handoff:** until a drive shows mode 5 (about 140 ms after the switch), it gets
  kp = kd = 0 and the whole torque in 0x6071, which is CST in mode 5. Then the PD
  crossfades into the drive over `blend_s` (20 ms).
- **When the PC takes the PD back:** on any cycle where a soft-limit wall, the
  velocity-limit damping or a torque clamp changes the law, that joint goes back
  to PC torque (kp = kd = 0) for the cycle. Leaning on a soft-limit wall therefore
  runs that joint from the PC, which is why the wall is soft (§1).
- **Torque cap:** the MIT RxPDO (0x1601) has no 0x6072, so each drive keeps a fixed
  SDO cap (`max_torque_permille`) for the whole session.
- **CSP contact backstop:** detection only. If the measured torque passes
  |feedforward| + margin and the joint is more than 3° off its target, the target
  gives way. The drive itself is not capped.
- **Refused:** stop searches on this launch (`arm limits`, stop-zero searches). They need the per-cycle
  0x6072 clamp, so run them without `mit:=true`.
- **Gravity:** MIT does not fix a wrong gravity model. Float has kp = 0, so it still
  depends entirely on g(q).
- **Gotos stay in CSP** on an MIT launch (MIT only changes Mode T). Add `--mode T` to
  `goto` / `goto-xyz` / `goto-pose` to move in MIT; see [goto-xyz](#arm-goto-xyz-tool-position).
  `arm repeat` also stays in CSP unless given `--mode T` (see §8).
- **One commander at a time.** The controller keeps one command buffer: the newest
  streamed message wins each cycle, and a goto runs only while it is newer than the last
  stream. Two `arm` runs (or a run plus the mirror) at once fight each other; the RT
  limits, clamps and watchdog still apply, but the motion is jerky.

### test_bench (generic joint table)

```bash
ros2 launch wisco_ethercat_ros2_hw test_bench.launch.py control_mode:=velocity
```

`control_mode` is `velocity`, `effort`, `mit` or `arm`. Details are in [§9](#9-single-joint-bench-test_bench).
Other arguments: `joints_file`, `models_file`, `calibration_file`, `update_rate`
(100), `command_timeout` (0.1 s), `use_mock_hardware`, `enable_motion`,
`demo:=true` (also starts the demo command script for velocity or effort).

---

## 3. Moving the arm: poses and demos

All of these need a running launch with `enable_motion:=true`. They run in
**Mode P (CSP)** with gravity feedforward. They plan a min-jerk path, the
controller runs it, and **the arm keeps holding the goal afterward**. Ctrl-C
during a move stops it and goes to rest. A second Ctrl-C, or `--no-rest`, holds
wherever the arm is.

### `arm rest`: hanging rest pose
```bash
ros2 run wisco_ethercat_ros2_hw arm rest
```
Slow move (0.25 rad/s) to J1 +90°, every other joint 0, kept 3° inside the soft
limits. A joint resting slightly past a soft limit (the wrist against its stop)
is allowed to start there. The launch runs this automatically with
`enable_motion:=true`. On hardware it then parks the gripper 5° short of its closed
stop (`gripper.park_gap_deg` overrides; the stops come from `arm show --gripper-stops`),
and `arm gravity` parks it the same way before measuring. A Ctrl-C rest at the end of
another run leaves the gripper where it is.

### `arm goto`: joint angles
```bash
ros2 run wisco_ethercat_ros2_hw arm goto 90 0 0 0 0 0 0
```
Seven angles in degrees, J1..J7. `--speed` sets the peak joint speed in rad/s
(default 0.25). Rejected if past a soft limit or inside a keep-out zone.
A straight line that would cut through the J1/J2 keep-out (e.g. rest ↔ J1 180°, J2 20°)
goes round its corner instead: it stops at a waypoint 3° clear of the zone (printed as
`via …`), then goes on. `arm rest` does the same. Without the waypoint the RT law
projects the line out of the zone, and when it switches which joint it holds, both
targets step in one cycle (J2 lurched to 2.5 rad/s on 2026-11-30).

### `arm goto-xyz`: tool position
```bash
ros2 run wisco_ethercat_ros2_hw arm goto-xyz 0.3 -0.2 0.1
```
tool0 X Y Z in metres, base frame. Position-only IK, seeded from the current
angles so it picks the nearest solution (no elbow flip). Rejected if IK does
not converge, or the result is past a limit or in a keep-out. It tries the wrist locked first, then
the wrist locked with the elbow seeded off its stop, then the whole arm, and takes
the first answer that is legal (inside the limits, clear of the keep-outs). tool0 is
still the old peg tip, 16 cm off J7's axis, so turning J7 moves it a lot: from a
straight hang a small move can spin the wrist tens of degrees.

`--mode T` (goto, goto-xyz, goto-pose) moves to the same IK goal along the
`arm impedance` min-jerk path in Mode T instead of CSP: the drive's MIT mode on a
`mit:=true` launch, PC torque (CST) otherwise. It springs at the goal for `--duration`
(default 1 s), then holds in Mode P. It lands within the spring's friction band
(about (friction + gravity-model error) / kp: 1-1.5 deg on J3/J4 at `--kp-scale 1`), so
it is less exact than CSP; `--kp-scale` up to 2.5 tightens it. A joint more than 5° off
its goal at the end (held back) prints "stopped short of the goal" and exits 1, so a
`&&` chain stops there. Run on arm01 in MIT at 0.6 rad/s (2026-11-27): smooth enough,
no stutter complaints; it landed 4–6 mm off close in and 12–19 mm at full reach (CSP:
1–5 mm). `goto-pose` has no keep-out fallback: a pose near the J1/J2 keep-out can solve
inside it from one seed and be refused.

### `arm goto-pose`: tool position and orientation
```bash
ros2 run wisco_ethercat_ros2_hw arm goto-pose 0.3 -0.2 0.1 0 90 0
```
X Y Z (m) plus ROLL PITCH YAW (deg), fixed-axis as in URDF
(R = Rz(yaw)·Ry(pitch)·Rx(roll)). Full 6-DOF IK, same checks as goto-xyz.

### `arm wave`: demo
```bash
ros2 run wisco_ethercat_ros2_hw arm wave --waves 3 --swing-s 0.6
```
Raises the hand (J2 117°, elbow 60°, forearm vertical), rocks the elbow ±15°
`--waves` times, then returns to rest. It runs as one goto path, so soft limits and
keep-outs apply. The wrist stays at 0°, so the J5/J6 flip (below) did not change it.

### `arm show`: the wishbone demo
```bash
ros2 run wisco_ethercat_ros2_hw arm show
```
Rest with the gripper open, raise and wave (elbow rocks, gripper tip up, opening and
closing), straight on into the reach, close hard on the wishbone, pull 11 cm toward
the stand while someone pulls the other way, lift, let go while J5 spins the gripper,
then rest. `--waves N`, `--swing-s S` as for `arm wave`.

| Option | Effect |
|---|---|
| `--gripper-stops` | Find and save the gripper's open and closed stops (done automatically the first time) |
| `--save-pose reach` / `--save-pose wave` | Save the current pose as the reach, or the wave's wrist, in `config/arms/arm01_show.yaml` |
| `--show-scale F` | Run every move at F (0.1..1) of normal speed |
| `--payload KG@x,y,z` | Put a load on tool0 in the gravity comp first (sticky; `0` clears). The 5 lb on the rod: `2.27@0,0,-0.048` |
| `--rt-clamp` | Torque clamps at the RT limits (`rt_max_torque_nm` in arm01.yaml; raised to 90 % of the peaks since 2026-11-30: J1/J2 54, J3-J5 30.6, J6/J7 9 Nm) and gravity feedforward on the rest move: for a heavy load |

### Joint test and heavy-load runs

```bash
ros2 run wisco_ethercat_ros2_hw arm joint-test [J1 J2 ...] --calib-version 18
```
From the pose the arm holds, each joint in turn jogs +A, -A and back while the others
hold. It trips (holds where it is and stops) on a tracking error over 2 deg, another
joint moving over 1 deg, or a speed over 2 x peak + 0.2 rad/s. It ends holding, with no rest move.
Speeds come from the measured position over 30 ms, not the drive's speed reading: a
gearbox stick-slip clunk under load reads 2-5 rad/s for 4-28 ms while the joint moves
about 1 deg, so a reading over the limit that the position does not show is only noted.

| Option | Effect |
|---|---|
| `--amp-deg A` | Jog amplitude (default 5 deg) |
| `--rom-frac F` | Sweep each joint over F of its soft-limit range (0.5 = half), centred on the pose and slid inside the limits; replaces `--amp-deg` |
| `--speed V` | Peak speed, rad/s (default 0.2) |
| `--side pos\|neg` | Only out to that side and back (default both); with `--rom-frac 1.0`, `pos` goes to the upper soft limit |
| `--trip-deg D` | Trip on a tracking error of D and on another joint moving D |
| `--keep-going` | Trips become notes on the joint's line and the test carries on. It still stops past 10 deg (any joint), the jogged joint over 2 x peak + 0.2 rad/s, or a held joint over 3.5 rad/s (speeds from the position over 30 ms) |
| `--yes` | No Enter between joints |
| `--payload`, `--rt-clamp` | As for `arm show`; also on `goto`, `goto-xyz`, `goto-pose` and `rest` |

The 5 lb load test from a level full lateral raise (J2 95 because of the v18 J2 zero
error, see the comment on shoulder_roll in arm01.yaml):
```bash
A="--calib-version 18 --rt-clamp --payload 2.27@0,0,-0.048"
ros2 run wisco_ethercat_ros2_hw arm goto 90 95 0 0 0 0 0 $A --speed 0.3 && sleep 3 && \
  ros2 run wisco_ethercat_ros2_hw arm joint-test J1 J2 J3 J4 J5 J6 J7 $A --rom-frac 0.5 --speed 1.0 --keep-going --yes
ros2 run wisco_ethercat_ros2_hw arm rest $A
```
Without `--rt-clamp`, every arm_stack command caps the drives at the procedure limits
(J2 12 Nm, J6 2.5 Nm), below what the 5 lb needs at full reach (J2 ~16, J6 ~3.1 Nm).
Results on 2026-11-28: J6 can move the load only with more than 4 Nm; J7 gives 1-9 deg
when other joints change its load, and stopped delivering more than ~2 Nm after the long
runs; J2 rings at about 6 Hz at 1 rad/s.

**Live torque table** (`arm torques`): run it in its own terminal next to any run. It
only listens to `/arm_controller/state` and never commands the arm, so it needs no
`--calib-version`. It redraws about 5 times a second and logs every controller cycle to
`~/arm_logs/torques_<time>.csv` (`--no-log` turns the log off, `--log-dir` moves it;
`--duration S` stops it after S seconds). Ctrl-C prints each joint's peak |torque|, the
angle it peaked at, and the time spent over its continuous rating.

```bash
ros2 run wisco_ethercat_ros2_hw arm torques
```

| Column | Meaning |
|---|---|
| `q`, `err` | Joint angle and target − actual, deg (`err` is 0 in Mode T) |
| `tau` | Measured torque (0x6077), Nm |
| `ff/cmd` | What we sent: the CSP torque offset 0x60B2 (gravity + payload + Coulomb kick), or the Mode T torque |
| `cap`, `%cap` | The 0x6072 cap sent this cycle, and \|tau\| as a share of it. In an MIT session it is the drive's fixed SDO cap (`max_torque_permille`), marked `*` |
| `peak`, `>rated s` | Largest \|tau\| so far, and seconds over the datasheet continuous rating |

`RATED` flags a joint over its continuous rating; `CAP` flags one at 80 % of its cap or more,
where the CSP backstop gives way. `FAULT` / `DISABLED` mark a drive that is not enabled: its
torque reading is stale, so it is left out of the peaks and timers. The cap and offset columns need a launch built after
2026-11-30 (older ones publish no cap and show `-`).

Reading a log back: `arm torques LOG.csv` prints each joint's peak |torque| (with the time
and angle), seconds over its rating, the highest share of the cap and the largest tracking
error, then plots measured torque, the torque we sent and the cap per joint against time,
with the continuous rating dashed. `--png OUT.png` saves the plot instead of opening a
window. The CSV has one row per controller cycle: `t_s`, `mode`, `mit`, the flags, then
`J<k>_q_deg`, `J<k>_target_deg`, `J<k>_qd_rad_s`, `J<k>_tau_nm`, `J<k>_ff_nm`, `J<k>_cap_nm`.

```bash
ros2 run wisco_ethercat_ros2_hw arm torques ~/arm_logs/torques_20261130_203908.csv
```

The built-in poses are `WAVE_POSE` and `REACH_POSE` in `arm_stack/control/show.py`.
Their J5/J6 angles were negated on 2026-11-27, when those joints' directions were
flipped (v18), so the arm still goes to the same physical poses. Poses saved before
that date are mirrored on J5/J6.

---

## 4. Compliant / hand-guided

These run in **Mode T (CST)**: we compute the torque, so you can push the arm.
They need a launch with `enable_motion:=true` and a non-relative calibration.

### `arm float`: teach / hand-guide
```bash
ros2 run wisco_ethercat_ros2_hw arm float
```
The arm floats in gravity comp with no stiffness, so you move it by hand. Per joint:
τ = g(q) + Coulomb help (deadband plus ramp, gain < 1 so it never self-drives)
− damping·qd + spring walls near the soft limits.

| Option | Effect |
|---|---|
| `--lock J,..` | Hold these joints stiff (names, indices or a 0/1 mask) |
| `--friction-gain G` | Coulomb help fraction, < 1 (default: joint config `float_friction_gain`, else 0.6) |
| `--damping D` | Viscous damping, Nm·s/rad (default: `float_damping`, else 0) |

arm01 defaults (2026-11-27): friction help 0.55 on every joint except J3 (0.35), and
damping 0.3 on J1–J4, 0.6 on J5, 0.3 on J6/J7. At 0.55, a push went mostly into J3,
the joint with the least friction left, and a joint kept drifting once it moved; this
fixed both. Lowering J1 to 0.35 as well felt worse.
| `--payload KG@x,y,z` or `NAME` | Point mass in tool0, added to gravity comp. `NAME` is a load measured by `arm payload` |
| `--duration S` | Stop after S seconds (default: until Ctrl-C) |
| `--record [PATH]` | Log every cycle to MCAP for kinesthetic teaching |

### `arm impedance`: spring around a pose
```bash
ros2 run wisco_ethercat_ros2_hw arm impedance
```
```bash
ros2 run wisco_ethercat_ros2_hw arm impedance 90 10 0 30 0 0 0 --kp-scale 1.5
```
Joint-space spring-damper plus gravity comp. Without angles, it springs about the
current pose. With angles, it follows a min-jerk path to them and springs there.
The anchor stays within a set distance of the actual pose, so a big push that is
released doesn't snap back at full clamp.

| Option | Effect |
|---|---|
| `--kp-scale S` | Stiffness × joint config kp (0–2.5, default 1) |
| `--kd-scale S` | Damping × joint config kd (>0–1.5, default 1) |
| `--spring-fraction F` | Max spring torque as a fraction of the torque clamp (default 1.0: J1/J2 build to ~11.5 Nm at 11.5°, then stay there; 0.5 topped out near 6 Nm and felt weak) |
| `--speed V`, `--payload`, `--friction-gain`, `--duration` | Same as above |

- **Ends at rest** (done, Ctrl-C or a trip) like every hardware stage. To chain goal moves,
  add `--duration S --no-rest`: it then holds in Mode P where the run ends.
- **Held back:** the anchor follows its path on a timer but never leads the arm by more
  than d_max, so a held arm feels the capped spring, not a growing one. When the move
  time plus `--duration` runs out, the run ends and holds where the arm is; it does not
  finish the move. That is by design.
- **Checked on arm01 in MIT (2026-11-27):** pushed 6–17° and released, it returned to within
  ~1°; hands-off it settles 0.1–1.1° off (gravity-model error + friction over kp).

---

## 5. Streaming from another program (Orin API)

For anything that commands the arm continuously (the Orin, a policy, teleop).
The topics are on `/arm_controller/`. **Stream at ≥ 50 Hz** (100+ is better): a
50 ms gap makes the arm hold. The newest message on any of these topics wins.

| Topic | Type | Mode | Contents |
|---|---|---|---|
| `~/joint_position` | `sensor_msgs/JointState` | P | position (required), velocity (optional feedforward, extrapolated between messages), effort (optional extra feedforward). Gravity and friction are added automatically. |
| `~/joint_torque` | `sensor_msgs/JointState` | T | effort per joint. All zeros floats the arm (gravity and friction are added unless `torque_compensation:=false`). An optional per-joint position adds a config kp/kd hold. |
| `~/goto` | `Float64MultiArray` | P | `[max_speed, q[n]]`, or several waypoints `[s1, q1[n], s2, q2[n], ...]` run as one smooth path. One message per move. |
| `~/command` | `Float64MultiArray` | P or T | Low-level: `[mode (0 P, 1 T), flags, friction_ff_gain, q[n], qd[n], kp[n], kd[n], tau_ff[n], torque_clamp[n]]`, NaN = unset, optional `[kg, x, y, z]` payload. This is what the `arm` procedures use. |
| `~/joint_state` | out | | position, velocity, measured torque every cycle |
| `~/state` | out | | `[t, mode, fallback, limit_hit, clamped, q, qd, tau_meas, tau_out, q_target, status, mode shown, sent: kp, kd, 0x607A, 0x6071, 0x6072 cap (Nm), 0x60B2 offset (Nm)]` |

### `orin_tester.py`: drive the Orin API by hand
```bash
ros2 run wisco_ethercat_ros2_hw orin_tester.py --rate 100 --speed 20 --max-torque 3
```
An interactive prompt. Sends nothing until the first command.

| Input | Effect |
|---|---|
| `p a1 .. a7` / `p J a` | CSP: move all joints, or one joint (deg, min-jerk at `--speed`) |
| `t J n [S]` / `t n1..n7 [S]` | CST pulse: n Nm on top of gravity comp for S s (default 0.1), then hold |
| `tc J n` / `tc n1..n7` | CST continuous torque, ramps over 0.5 s, stays on until `hold` or `rest` |
| `speed DEG_S` | Change the CSP move speed |
| `s` | Print the state |
| `hold` | Stop streaming, so the controller holds |
| `rest` | Stop and run `arm rest` |
| `q` / Ctrl-D / Ctrl-C | Rest, then quit (a second Ctrl-C stops the rest move and holds). |

Everything is capped at `--max-torque`.

---

## 6. Watching without moving

| Command | Needs | What you get |
|---|---|---|
| `arm status` | nothing | Active calibration version, relative or URDF coordinates, what it contains |
| `arm telemetry --cyclic` | launch **stopped** | Live joint positions and drive status with enabling **off**. Move the arm by hand. Ctrl-C releases the bus. |
| `arm telemetry --log-angles FILE.csv` | launch stopped | Save labeled poses from live feedback. The first pose is the baseline. Ctrl-C to finish. Add `--manual-shoulders` to log measured J2/J3 alongside. |
| `arm telemetry --diagnose-encoders` | launch stopped | Compare the drive encoder registers with cyclic positions |
| `arm reset-faults` | launch **running** | Re-enable drives in FAULT. The controller holds them where they are; nothing moves. `arm guard` (started by the launch) does this on its own and then rests. |
| `arm torques` | launch **running** | Live per-joint torque table (measured, sent, cap, vs the datasheet rating), every cycle logged to CSV. Read-only: runs next to any other `arm` run. See [Joint test and heavy-load runs](#joint-test-and-heavy-load-runs). |
| `ros2 topic echo /joint_states` | launch running | Positions from the launch |
| `arm export pace SESSION.mcap OUT` | logs | Convert a session for PACE |
| `arm export lerobot OUT A.mcap [B.mcap ...]` | logs | LeRobot dataset (`--repo-id`, `--fps`) |

Stage commands log MCAP sessions to `~/arm_logs` (`--log-dir`, or `--no-log` to turn it off).

---

## 7. Zeroing and references

Ways to establish *where zero is*. Most need the **launch stopped**, because they
run their own bus. All of them write a new calibration version under
`config/calib/arm01/`. Older versions stay in the history.

| Command | Motors | What it does |
|---|---|---|
| `arm reference` | **off** | Saves the current resting pose as 0 relative degrees. After it, the arm can only hold (no CAD gravity, motion rejected). |
| `arm autocal` | on, after `yes` | With a relative reference: captures the start, runs bounded checks ±10° (`--travel-deg`, min 0.5) and fits gravity locally. No stop search. Holds afterward. |
| `arm autocal --stop-zero` | on | OpenArm-style: start roughly at `home_pose_rad` (`--stop-tolerance-deg`, default 10; `--stop-pose home/hanging`). Each joint creeps twice into its nearer mechanical stop under a torque clamp. The contacts must repeat within 0.25°. The encoder zero is set so the contact reads the CAD angle. J1 has no hard stop and keeps the rough reference. Saves only if all joints pass. |
| `arm autocal --verify-stop JOINT` | **off** | Seat a stop by hand twice and compare it with the configured endpoint |
| `arm autocal --cad-align` | off | Re-zero the latest stop-zero so its measured stops sit on the CAD stop angles (`--old-directions` if the direction table changed) |
| `arm autocal --check-encoder JOINT` | off | Compare all encoder readings during a small hand movement |
| `arm autocal --record-sweep` | on | Record a relative joint sweep to CSV |
| `arm commission --write-config` | **off** | Passive: measure encoder directions and scales, zeros and usable limits from physical angle-reference prompts |
| `arm zero` | off | Zeroing jig: 5 re-seats, spread < 0.1° |

---

## 8. Calibration stages

Each stage prints a PASS/FAIL report and writes a new calibration version if it
passes (`--force` writes it anyway). Hardware stages need a running
`arm01.launch.py` with motion enabled. After a stage, the arm moves to rest
unless `--no-rest` is given. `--quick` runs fewer poses and cycles.

| Stage | Mode | What it does | Pass |
|---|---|---|---|
| `bringup` | P (10% clamp) | Slaves in OP, DC locked. Jogs each joint and checks that the gravity holding-torque sign matches the URDF (catches reversed joints). You confirm each jog by eye. `--write-config` saves directions, `--soak-s` sets the hold soak time. A light wrist load can hide a reversed wrist joint (J5/J6 on arm01 until 2026-11-27): check those with an offset load. `arm gravity` backs this up: it refuses to write any fit (even with `--force`) when a joint's holding torque doesn't follow model gravity (correlation under 0.8). | Signs match |
| `indicator` | P | Commands 0° then 90°. You type the real angle from a protractor, inclinometer or dial indicator. | 90° step within 0.5° |
| `zero` | off | Jig zeroing (see §7) | Spread < 0.1° |
| `limits` | P, clamped | Creeps into each hard stop, sets soft limits 3° inside. Joints with `hard_stops: false` use the URDF range. Refused in a `mit:=true` session. | Stops found |
| `kt` | P | Known mass on a lever, raised and lowered with and without load: output torque constant. Three loads check linearity. | Within 15% of datasheet |
| `gravity` | P | Slow up/down sweeps at many poses. Fits each link's first moment (`--fit-masses` also fits masses). Data is always saved to `~/arm_logs/gravity_*.yaml`. | Fit residual |
| `gravity-check` | T | Floats at N poses for 3 s, measures drift, gives the gravity residual per joint, then finds the largest non-creeping `float_friction_gain` (`--tune-joints`, `--no-tune`, `--payload`). | Drift bounds |
| `friction` | P | Constant-speed sweeps, 5 speeds × 2 directions. Fits Coulomb + viscous friction. | R² > 0.9 |
| `latency` | P and T | Position chirp (servo lag) and torque chirp (bus and drive transport delay) | — |
| `pivot` | T (hand-guided) | Probe tip in a table divot, 20–30 configurations. Forward kinematics must land on one point. | Spread < 3 mm |
| `plate` | T (hand-guided) | Probe into the divots of a machined plate, with and without a load. Fits zeros, kinematic overlay and stiffness. | Fit |
| `mocap-calib` | P | 50–100 poses with a flange marker cluster. Fits zeros, kinematics, base and marker transforms, compliance and backlash. | Fit |
| `pace` | P | Chirp per joint, replayed in sim, CMA-ES fits armature, friction, delay and CSP gains | Fit |
| `mocap-repeat` | P | ISO 9283 repeatability. Separates backlash, compliance, thermal drift and control error, then tunes settings (`--write-config`). | — |
| `repeat` | P, or T with `--mode T` | ISO 9283: 20 min warm-up, 5 poses × 30 cycles (`--quick`: 6), every pose approached from the same side, which hides gear backlash. `--indicators` uses the dial-indicator cube; with one indicator, type one number per cycle. `--approach both` alternates the side per cycle (`--quick`: 10 cycles, 5 per side): RP is judged per side and the gap between the sides (backlash at the tip) is reported. `--mode T` (on a `mit:=true` launch: drive MIT) reaches each pose along the impedance path, settles `--duration` s (default 1), and holds it in Mode T while it is read, so no CSP loop pulls the arm onto the target. `--kp-scale`/`--kd-scale` set the spring as in `arm impedance`. The warm-up and the moves home stay in CSP. `arm repeat J1..J7` (deg, right after `repeat`) or `--here` measures that one pose instead of the 5 ISO poses, e.g. one in reach of a single indicator: hand-guide there with `arm float --no-rest`, Ctrl-C to hold, then `repeat --here`. `--warm-min M` sets the warm-up (default 20, 0 skips it right after a warm run). `--lift-mm L` (CSP, or Mode T with `--mode T`: the moves above, down and up ride the spring, the hold is Mode T, the trips home are CSP): each cycle moves to a joint pose with the tool about L above the pose (position IK) and goes home to rest, then comes back to the pose above and down onto it, all with ordinary joint moves. At the arm01 poses tried, the tool drifts about 1 mm sideways on the way down. With `--here`, the pose above is checked before anything moves, so a bad spot errors without sending the arm to rest. With `--approach both`, the − side goes 2 mm past the pose and back. `--payload KG@x,y,z` (either mode) puts a load in the gravity comp before the warm-up, and it stays set for the CSP moves too. Without it, any sticky payload is cleared. In Mode T, RP includes where the spring stops inside the friction band. A repeating gravity-fit error only shifts the mean, so expect a larger reversal gap than in CSP. | RP < 0.5 mm, drift < 0.25 mm |
| `validate` | P | Release gate: repeatability, hold and more (`--replay` takes teleop sessions). Report saved beside the calibration. | All four tests |
| `all` | — | Every stage in order. **`--sim` only.** `--no-mocap` uses the plate and indicator chain. | — |
| `rig --arm bench01 --serial SN [--model x4_36]` | — | Single-actuator lever rig: zero, kt, gravity, friction, latency, stored per serial | — |

Stages that need more joints than the arm has report SKIP.

### `arm payload`: measure a load

```bash
ros2 run wisco_ethercat_ros2_hw arm payload --name cup --mass 0.35
```

Finds the load's mass and centre of mass, so you never measure or guess them.

1. Pass 1 runs 11 poses (5+2 with `--quick`) without the load. Each pose is swept up
   and down so friction cancels.
2. The arm waits at home and prompts you to mount the load.
3. Pass 2 runs the same poses with the load.

Because the result comes from the difference between the two passes, errors in the
arm's own gravity model cancel.

- **`--mass KG`** is optional. Giving a scale reading leaves only x, y, z to fit, which
  makes the centre of mass steadier. Without it the mass is fitted too.
- **`--no-baseline`** skips pass 1 and subtracts the gravity model instead. It takes
  half the time but carries the model's error.
- **Output:** mass, centre of mass in tool0 with its ± error, and how much of the load
  torque the fit explains on held-out poses (pass ≥ 75%).
- **Saved to** `config/payloads/<arm>/NAME.yaml`. Use it as `--payload NAME` on float,
  impedance and gravity-check. No calibration version is written.
- **Sim check** (`--sim --sim-load KG@x,y,z`): it recovers the load to 3 mm when the sim
  model is exact. Uncalibrated zeros (±5°) and torque scales (±10%) bend the result by
  about 30 mm, so on the arm the torque-scale accuracy is what limits it.

Sim smoke test of the whole chain:
```bash
ros2 run wisco_ethercat_ros2_hw arm all --sim --quick --fresh
```

---

## 9. Single-joint bench (test_bench)

`test_bench.launch.py` with the generic joint table (`config/joints.yaml`). The
SafeCommandController sits in front of the drives: stale commands time out
after 0.1 s, NaN is rejected, magnitudes are clamped, and commands back off near
the soft limits. Commands are `Float64MultiArray`, one entry per joint in table order.

| `control_mode` | Drive | Topic | Values per joint | When stale |
|---|---|---|---|---|
| `velocity` | CSV 9 | `/velocity_controller/commands` | rad/s | Velocity 0 |
| `effort` | CST 10 | `/effort_controller/commands` | Nm | Damping only |
| `mit` | PVT 5 | `/mit_controller/commands` | `[p, v, τ_ff, kp, kd]`, optional 6th: drive mode 5 / 8 / 10 | kp 0, kd = damping, mode 5 |
| `arm` | CSP/CST | ArmController, as in §5 | | Hold |

```bash
ros2 topic pub -r 50 /velocity_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.2, 0.0, 0.0, 0.0]}"
```

**MIT notes:**
- Gains are output-side Nm/rad and Nm·s/rad, the same units as the arm config.
  kp is clamped to `mit_max_kp` and kd to `mit_max_kd` (top-level joint-table keys,
  default 20 / 2).
- It uses RxPDO 0x1601, so it doesn't work on legacy firmware. 0x1601 has no 0x6072,
  so the torque cap is a fixed SDO value.
- It needs `ethercat_driver_ros2`'s cia402 plugin to pass 0x607A through in mode 5.
  Otherwise the plugin sends the actual position and the spring does nothing.
- A 6th value per joint switches the drive between 5, 8 (CSP, follows p) and 10
  (CST, applies τ_ff) during a run. The target is still clamped to the soft limits, so
  a joint resting outside them moves to the limit when it switches to CSP.

Bench check on arm01 J5 (forearm yaw, hanging), 2026-11-27:

| Check | Result |
|---|---|
| Firmware takes 0x1601 + mode 5 | Yes, all 7 drives (0x6061 = 5, status 0x237) |
| τ_ff (kp = 0) | ±0.30 Nm commanded → +0.298 / −0.295 Nm measured |
| kp units | torque / (kp·error) ≈ 1.1, so output-side Nm/rad |
| Stiffness, 0.05 rad steps, kd = kp/30 | kp 20 → 100 with no buzz (ripple ≤ 0.2 mrad, torque noise ≤ 0.1 Nm). kp 10 can't beat about 0.65 Nm of friction. With no integrator, about 3–4 mrad of friction error is left at kp 100. |
| Switching 5 ⇄ 8 ⇄ 10, one joint and all 7 | No bump (≤ 1 mrad). 0x6061 shows the new mode 125–155 ms after the command, the same on every joint. |

Bench scripts:

| Command | Needs | What it does |
|---|---|---|
| `bringup_check.py` | velocity mode | Jogs each drive in bus order. Checks that only that joint moved, the right way, and asks you to confirm. Catches a wrong `bus_position` or `direction`. |
| `multi_velocity_cmd.py` | velocity | Demo velocity commands (`demo:=true`) |
| `multiple_act_command.py` | effort | Demo torque commands with stiction feedforward (`demo:=true`) |
| `example_torque_command_ros_node` | effort | Torque pulse on one joint |
| `pp_test --position N [--move]` / `--all [--move]` | **no launch** | Standalone master, PP mode (1). Without `--move` it only checks the PDO mapping. With `--move` it makes a trapezoidal move. |

---

## 10. Offline tools

No hardware needed.

| Command | What it does |
|---|---|
| `ros2 run wisco_ethercat_ros2_hw drive_telemetry.py [--log FILE]` | Live supply voltage (now, min, max), motor current (A rms, peak, % of rated; from 0x6077, the same reading as effort) and motor/drive temperature per drive, from TxPDO 0x1A02 via `/dynamic_joint_states`. Read-only, runs beside any launch. Raw drive units (the ESI gives none: check against a meter and a cold drive). Sampled at the joint_state rate, not 250 Hz. A joint row's `drive_telemetry: false` goes back to TxPDO 0x1A00 if a drive refuses 0x1A02 |
| `ros2 run wisco_ethercat_ros2_hw check_urdf.py` | Checks URDF limits, axes and effort against the actuator models |
| `python3 tools/workspace_map.py` | Reachability and manipulability voxel map of tool0 |
| `python3 tools/ik_benchmark.py` | IK solver benchmark |
| `python3 tools/check_model_pinocchio.py` | Sanity-checks the Pinocchio model |
| `tools/isaac/`, `tools/cad/` | Isaac Lab sim and CAD export helpers |

---

## 11. Which one do I want?

| I want to... | Run |
|---|---|
| Watch per-joint torque live during a run (load tests) | `arm torques` in its own terminal |
| See joint angles while moving the arm by hand, motors off | `arm telemetry --cyclic` (launch stopped) |
| Power up and hold | `arm01.launch.py enable_motion:=true` |
| Send it to a joint pose | `arm goto J1..J7` |
| Send the hand to a point / pose | `arm goto-xyz X Y Z` / `arm goto-pose X Y Z R P Y` |
| ... smoothly and compliant, through MIT | the same with `--mode T --speed 0.6` (`mit:=true` launch) |
| Measure the hardware's own repeatability (drive loop on the output encoders) | `arm repeat --indicators --approach both` |
| Teleop / mirror in MIT (how the final robot runs) | `mj teleop --mirror --mirror-mode T` (wisco_mujoco, `mit:=true` launch) |
| Measure repeatability as the final robot would run (MIT, no CSP loop) | `arm repeat --indicators --approach both --mode T` (`mit:=true` launch) |
| Put it back to rest | `arm rest` |
| Move it by hand with gravity comp | `arm float` |
| Make it springy around a pose | `arm impedance` |
| Run the wishbone demo | `arm show` |
| Check the gravity model | `arm gravity-check` |
| Poke it with a torque pulse | `orin_tester.py`, then `t J n` |
| Drive it from code | `/arm_controller/joint_position` or `~/joint_torque` at ≥ 50 Hz |
| Re-zero against the mechanical stops | `arm autocal --stop-zero` |
| Check one actuator on the bench | `test_bench.launch.py control_mode:=...` |
