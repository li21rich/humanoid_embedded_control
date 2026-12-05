# Context for a new chat: arm01 after the J5/J6 flip (2026-11-27 morning)

Repo: ~/Code/wisco_ws/src/wisco_ethercat_ros2_hw. The arm CLI is `ros2 run wisco_ethercat_ros2_hw arm ...`. The launch is `ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true` (add `mit:=true` for MIT mode). The mirror/MuJoCo package is ~/Code/wisco_ws/src/wisco_mujoco (`ros2 run wisco_mujoco mj ...`). modes.md in the repo documents every mode.

## Where things stand

**Gravity comp is done as far as the data allows. Do not chase a passing v21 and never force a false pass.**

- Root cause of the old gravity failures: J5 and J6 ran reversed until calibration v18/v19. v16 "passed" only because, without the gripper, the wrist carried 0.05–0.07 Nm of gravity, under its friction, so the sign was invisible. With the flip fixed, the gripper fits at 0.55–0.57 kg in three separate runs (it fitted at 0.78–0.81 kg reversed).
- Loaded calibration: `config/calib/arm01/2026-11-27_v20.yaml`. It is a link first-moment refit on top of v19, from the 24+8 pose run `~/arm_logs/gravity_20261127_052816.yaml`. It is marked `accepted: true, passed: false` with a comment explaining why. The link2/link4 COM shifts (111 / 76 mm) are not physical.
- v20's held-out worst error on its own run (Nm): J1 0.17, J2 0.33, J3 0.22, J4 0.44, J5 0.11, J6 0.68, J7 0.19.
- Independent check on 6 fresh poses, gripper parked (`~/arm_logs/gravity_20261127_071358.yaml`), v20 error vs friction (Nm):

  | Joint | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
  |---|---|---|---|---|---|---|---|
  | v20 error | 0.42 | 0.25 | 0.11 | 0.32 | 0.04 | 0.37 | 0.24 |
  | Friction | 0.54 | 0.58 | 0.43 | 0.42 | 0.32 | 0.44 | 0.27 |

  Every joint is under its friction. That refit itself failed (no better than v20 on J2, J5, J6) and was not written.
- J6 is the only unresolved joint. Its measured torque at a repeated pose varies by 0.32 Nm with the gripper open and 0.42 Nm with it parked. J7, with the same X4-10 motor and the same gripper, repeats to 0.006 Nm. The leading suspect is play or friction in J6's crank-and-rod wrist linkage. That is unproven; the check is feeling for play by hand with the drives off. No model can beat J6's own measurement.
- kt has never been measured. An offline scan showed a ±15% elbow torque scale does not explain the elbow error, so kt is not the cause and the user will not do a known-mass test.
- gravity-check on v20 printed PASS, but weakly: only J2 (0.19 Nm) and J5 (0.02 Nm) moved. "Did not move" only proves a joint's error is under its breakaway.
- Position modes (rest, goto, show, wave, mirror) are unaffected by these errors. Impedance shifts its settle point slightly (about 0.2° at the shoulders, 1–2° at the wrist). Only float (no spring) drifts.
- Float: friction help is 0.55 on all joints (arm01.yaml). There is mild drift. Virtual walls start 10° inside the soft limits and push the arm back near the body; that is by design.
- Impedance: soft-limit wall at 10× max_torque per rad. `SPRING_FRACTION` is 1.0 by default. Tested in CST and MIT.

## Changed today

- `arm_stack/calib/gravity.py`:
  - **Direction guard.** It refuses to write any fit, `--force` included, when a loaded joint's holding torque correlates under 0.8 with model gravity. It also lists the joints it could not judge. It would have refused the Nov 26 pre-flip data; today all joints are at +0.90 to +1.00.
  - `--from-data` can run the plain link fit.
  - New `--fit-poses` / `--test-poses` options.
  - It parks the gripper before measuring.
- `arm_stack/control/goto.py`: goto-xyz's IK tries, in order: the wrist locked, then the wrist locked with the elbow seeded 30° off a nearby limit, then the whole arm. The first answer that is legal wins. This fixes the false "inside a keep-out zone" rejections. It has been replayed offline from the real angles but **not yet run on the arm.**
- Gripper park (`park_gripper` in `arm_stack/control/show.py`): `arm rest`, including the one the launch runs at startup, closes the gripper to 5° short of its closed stop. The stops in `config/arms/arm01_show.yaml` are closed 143.14°, open 76.52°; `gripper.park_gap_deg` overrides the gap. A Ctrl-C rest leaves the gripper where it is.
- `arm repeat --approach both`: alternates the final approach side per cycle and reports each side's repeatability plus the reversal gap. It also accepts one typed number per cycle for a single indicator. Checked in sim only.
- `arm show` WAVE/REACH poses and the cheer spin are negated for the J5/J6 flip. `arm wave` is unchanged (its wrist is at 0).
- `impedance.py` `SPRING_FRACTION` is 1.0. `arm01.yaml` `float_friction_gain` is 0.55. modes.md is updated for all of the above.
- `ethercat_driver_ros2`: commit `610ed49` on the fork's `wisco` branch, not pushed. In the generic cia402 plugin it passes the commanded 0x607A through in vendor mode 5 (MIT) as in CSP. Inert unless a drive is in mode 5, and required for MIT mode.

## Open items, in order

1. **Run the goto-xyz check on the arm** (from rest, normal or MIT launch). The tip should go 10 cm up, 10 cm along base x, 10 cm up, then back:
   - `arm goto-xyz 0.051 -0.303 -0.449`
   - `arm goto-xyz 0.151 -0.303 -0.449`
   - `arm goto-xyz 0.151 -0.303 -0.349`
   - `arm goto-xyz 0.051 -0.303 -0.449`

   The first move spins J7 about 74°. That is correct: tool0 sits 16 cm off J7's axis.
2. **tool0** is still the old PLA peg tip (link7 offset 0, 0.163, 0.028 m). Replace it from the permanent gripper's CAD when it arrives; the user will send the CAD, and no measuring tape. IK, mirror and teleop aim at tool0.
3. **Mirror test** (`ros2 run wisco_mujoco mj teleop --source scripted --mirror --radius 0.02`) works. It shows the known drive-side stutter (factory gains, not to be tuned).
4. **Precision gauge (Lucas):** `arm repeat --indicators --approach both --quick`.
   - With one DIGR-0105, set the first row of `indicator_cube.axes_in_base` in arm01.yaml to the plunger direction, then re-stamp the hash.
   - There is no cube fixture; read off a flat face on the gripper body.
   - The 20-minute warm-up still runs.
   - All actuators have output-side encoders, so gear backlash sits inside the drive loop; expect a small reversal gap.
5. **Then the old plan:** Quest headset and teleop; the permanent gripper (one refit with `arm gravity`; the direction guard protects it); drive step-response ID for the sim; then Rockchip.

## Bus

- Single-frame drops (WC 0, recovered on the next cycle) started with the 04:51 launch on 2026-11-27, with none in earlier launches.
- The drives' link-error counters showed accumulated errors on three links:
  - J6↔J7 (slave 5 port 1), the worst at 159 invalid frames;
  - J2→J3;
  - laptop→J1 (the accidental unplug).
- Cleared at 06:57; no new errors after, and no drops for over an hour.
- 19:11–19:14 the J5→J6 link went intermittent, then dead (bus stopped at 5 drives; J5's port showed no physical link even after a power cycle). Swapping the J5→J6 connection fixed it: 8 drives, clean launch to rest at 19:3x, zero link errors.
- If drops return, check the J5→J6 and J6–J7 cables first. Read the counters with `for i in 0 1 2 3 4 5 6 7; do ethercat reg_read -p $i -t raw 0x0300 8; done` and clear them with `ethercat reg_write -p N -t uint8 0x0300 0`.

## 5 lb payload (for Tim)

The published table is https://claude.ai/artifact/XJF2RjqD9aZCPc6PFCf5hf (version 3). Setup: no gripper (no J8); 2.27 kg on the J7 flange, on J7's axis, 3–10 cm out.

- **Model:** CAD/URDF link inertias, not v20. v20's fitted COMs are tuned for compensation with the temp gripper and are not used for predictions. The v16 no-gripper fit gives 1–2 N·m less, so CAD is the conservative choice.
- **Result:** every joint is under its continuous rating even in its worst pose. Worst cases: J1 14.4/20, J2 16.6/20, J3 9.0/10.5 (86%), J4 8.0/10.5, J5/J6 1.7, J7 0.1 N·m. The straight-arm lateral raise is fine in every twist.
- **Earlier versions were wrong:** they kept the 0.55 kg gripper and put the weight 15–25 cm out to the side.
- **Before measuring the payload** (`arm payload --mass 2.27`): raise the J1/J2 procedure clamp (12 N·m). The RT clamps already cover it.
- **Off-axis mounting:** if the weight mounts off J7's axis, rerun the numbers.

## Constraints from the user

- Factory drive gains only. Don't propose gain changes as a fix.
- Stay at 250 Hz; 1 kHz makes the drives drop RxPDO.
- Don't modify ethercat_driver_ros2 without the user's OK.
- Run no tests unless asked.
- Run arm motion in visible terminal tabs. Drive arm runs without step confirmations.
- No long sleeps while watching runs.
- After any arm01.yaml edit, re-stamp `joint_config_hash` in the latest calibration (v20). Otherwise the launch refuses with "Joint configuration changed since calibration".
- The arm goes limp when the launch stops or the bus drops. Stop it only at rest (the arm hangs on its stand). Ctrl-C in any arm run goes to rest.
- Never force or game a pass. When a check passes, say what it actually proves.
- Not needed, dropped: the input shaper and the soft position latch for float.
