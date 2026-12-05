# Context for a new chat: arm01 gravity comp with the temp gripper (unsolved)

Paste this as the first message of the new chat. Repo: `~/Code/wisco_ws/src/wisco_ethercat_ros2_hw`
(the `arm` CLI is `ros2 run wisco_ethercat_ros2_hw arm ...`; the launch is
`ros2 launch wisco_ethercat_ros2_hw arm01.launch.py enable_motion:=true`). Times below are
local (2026-11-26 evening).

## Where we are and why this matters

The plan after the temp gripper went on was, in order:
1. **Refit gravity with the gripper** (`arm gravity --fit-masses`), relaunch, confirm with `arm gravity-check`.
2. **Arm tests:** `arm impedance` (and the contact backstop), the raised limits, `arm goto-pose`.
3. **Precision gauge:** `arm repeat --indicators --quick`, with one Clockwise DIGR-0105 (0.01 mm).
4. **Then mirror + MuJoCo + Quest:** `mj teleop --source scripted --mirror --radius 0.02`, then the Quest headset setup and teleop.
5. **Later:** Grant's permanent gripper (same `gripper:` slot / J8, refit once) and drive-loop identification (step responses) to replace the placeholder gains in the sim.

Step 1 never passed. Every gravity fit with the gripper failed, so we parked it, forced an
accepted fit, and spent the session on a scripted demo (`arm show`, the wishbone wave and
reach) instead. **The gravity comp is the open task.** Everything that runs on the drives'
position loops (rest, goto, wave, show, joint-test) is fine. Float and impedance drift,
because there the gravity model alone holds the arm.

## Hardware changes since the last passing fit (v16, 2026-11-24, no gripper)

- **Temp gripper:** an X4-10 MyActuator parallel gripper (rail/crank) on J7's output, EtherCAT bus position 7. It replaced the PLA peg that `tool0` points at. The peg is gone; the wrist linkage (J6 crank and rod) is untouched.
- **Mass:** the fits put it at about 0.78–0.81 kg, 24–38 mm from the link7 origin. It was never weighed (no scale).
- **Cable:** its cable runs only from J7 to the gripper, not along the arm (the user confirmed).
- **Software layout:** the gripper is the 8th drive, `gripper` in `/joint_states`, with its own `gripper_controller` (ParallelGripperCommand). It is not in the 7-joint arm model or controller, so in gravity terms it is extra mass on link7.
- **`tool0`** still points at the old peg tip, not the gripper's fingertips. The fingertip offset is unknown.
- **Drive gains:** factory on every drive (the user wants no custom gains). Read back now: the X4-10s at positions 5–7 have spd_kp 0.005864 and pos_kp 0.0377. J1–J5 have spd_kp 0.01 and pos_kp 0.05 (position 4 read). The Nov 23 J6/J7 tuning (0.03 / 0.15) is gone after a power cycle.
- **Update rate:** 250 Hz; 1 kHz makes drives drop RxPDO.

## What happened, in order

1. **First `--fit-masses` went wild** (`gravity_...205442` session; the user Ctrl-C'd it at measurement 1/18). Every joint oscillated at about 1.4 Hz, with up to 16° tracking error from the first sample; on Nov 24 it held within 0.3°.
   - That launch saw 8 slaves while the config mapped 7. The user says that was not the cause.
   - It did not recur after the gripper was added as an 8-drive config.
   - The cause was never pinned down.
2. **`--fit-masses` on 8 drives:** FAIL (`~/arm_logs/gravity_20261126_211139.yaml`).
   - The full refit wanted link centers of mass 8–30 cm off the URDF, which isn't physical.
   - Held-out residuals: J1 0.34, J2 0.54, J3 0.44, J4 0.18, J5 0.87, J6 0.61, J7 0.40 Nm.
   - Repeat at the same pose was 0.02–0.11 Nm, and the poses matched Nov 24's to 0.02°.
3. **`--fit-tool` (new, sweep method):** keeps v16's arm fit and springs and fits only a mass and COM on link7. FAIL (`gravity_20261126_212756.yaml`).
   - Result: 0.782 kg, COM [+0.0024, +0.0211, +0.0319] m in link7.
   - Residuals: J1 0.51, J2 0.61, J3 0.70, J4 0.75, J5 0.54, J6 0.37, J7 0.61 Nm.
   - **J1 and J3 got worse than with no tool modelled at all** (0.24 Nm).
4. **Ruled out:**
   - **A point mass on link4–7:** fits worse on held-out poses.
   - **link7 mass plus a per-joint offset:** fits worse on held-out poses.
   - **link7 mass plus a per-joint spring:** fits worse on held-out poses.
   - **Flipping the J5/J6/J7 torque sign:** rms only improves 0.36 → 0.33 Nm.
   - **Weighting the fit by friction:** no change.
5. **Delta analysis (today's run minus Nov 24's, at the same 16 poses):** this isolates what the gripper changed. Each joint's change compared with what a rigid link7 weight predicts:

   | Joint | Change vs rigid-weight prediction | Unexplained, fitted alone |
   |---|---|---|
   | J1, J2 | 0.9×, correlation 0.93–0.95 | J1 0.30 Nm |
   | J3 | 1.1× | 0.27 Nm |
   | J4 | 1.4× | — |
   | J5 | **−2×, the opposite sign** | — |
   | J6 | uncorrelated (0.1) | — |
   | J7 | 3× | — |

   - About 0.3 Nm stays unexplained per joint even when each joint is fitted on its own.
   - **J5 is an X4-36 at bus position 4**, so the gripper's wiring can't affect its readings.
6. **Vibration** (the user saw the whole arm shake during the sweeps):
   - The torque data has a whole-arm mode at about 2.4–2.7 Hz with the gripper, against about 3.7 Hz on Nov 24. J2's torque ripple is about 3×.
   - The encoders barely see it (0.03–0.05° ripple).
   - Tap test: J1 rang at 2.95 Hz, damping ratio 0.19. J7 rang at 3.7 Hz, damping ratio 0.09. The others were well damped.
   - The stand is solid (the user checked).
   - Hypothesis, not confirmed: stick-slip during the slow sweeps (0.056 rad/s) kicks this mode while torque is being averaged.
   - Moves between poses also excite it: J2 oscillation rms 0.050° → 0.120°.
   - An input shaper (about 2.7 Hz) was proposed and not built.
7. **`--fit-tool --static`** (hold each pose, approach from both sides): FAIL (`gravity_20261126_214352.yaml`).
   - Result: 0.809 kg, COM 24 mm from link7.
   - Residuals J1 0.55, J3 0.76, J5 1.15 Nm.
   - **Repeatability got much worse:** J4 and J5 varied 0.45 Nm between visits to the same pose, against 0.02–0.06 Nm with the sweeps.
   - So the sweep method is better here.
8. **Wrong turn:** I misread "the rod" as the wrist parallelogram. It was the PLA peg. The cantilever and parallelogram theory is void.
9. **Forced v17:** `arm gravity --fit-tool --from-data ~/arm_logs/gravity_20261126_212756.yaml --force` wrote `config/calib/arm01/2026-11-26_v17.yaml`.
   - It contains v16 plus the gripper folded into link7.
   - It has `gravity_validation: {passed: false, accepted: true}`, with a comment.
   - Both the launch's gravity switch (`hardware_config.py`, about line 613) and the CLI's float/impedance/gravity-check gate (`cli.py`, about line 594) honor `accepted`.
   - The worst gravity error drops from about 2.0 Nm (v16 with the gripper unmodelled) to about 0.75 Nm.
10. **`arm gravity-check` on v17:** FAIL.
    - **J2:** drifts 0.75 Nm against 0.63 Nm of friction.
    - **J6, J7:** drift about 0.43–0.49 Nm against about 0.35 Nm. The model thinks the wrist carries only 0.19 Nm of gravity; it actually holds 0.4–0.5 Nm.
    - **J3, J4, J5:** too sticky to drift.
    - **Its friction-gain suggestion:** don't apply its `--write-config`, which proposes J6 = 0.
11. **Float in practice:** slow creep of 0.5–2°/s, mostly J6/J7, sometimes J1/J2. A soft position latch for float was proposed and not built. The float overspeed trip was raised to 4 rad/s (`float_mode.py`, `VEL_LIMIT_FRACTION = 2.0`).

## Candidate causes still open (none confirmed)

- **Wrist geometry or inertials in the URDF are off.** v16 was fitted with almost no wrist load, so errors there didn't show until 0.8 kg went on.
- **Torque scaling:** the kt values are datasheet numbers, and `arm kt` was never run. A per-joint scale error would grow with the load, which fits J4 at 1.4× and J7 at 3×.
- **The gripper shifting on its rail or crank** as the wrist turns, so its COM moves with the pose.- **Vibration or stick-slip contaminating the sweep averages.** The data repeats to about 0.03 Nm, so it would have to be a repeatable bias.
- **J5's opposite-sign response** is the oddest clue and worth chasing first. Possibilities: a J5 sign or kt problem, a URDF axis or frame error at the forearm, or crosstalk.

## Constraints from the user

- Factory drive gains only. Don't propose gain changes as a fix.
- Stay at 250 Hz.
- Don't modify `ethercat_driver_ros2` without the user's OK.
- Run no tests unless asked.
- Run arm motion in visible terminal tabs. Drive arm runs without step confirmations.
- No long sleeps while watching runs.
- After any `arm01.yaml` edit, re-stamp `joint_config_hash` in the latest calibration (v17). Otherwise the launch refuses with "Joint configuration changed since calibration".
- The arm goes limp when the launch stops or the bus drops. Stop it only at rest (the arm hangs).

## Useful files

- **Nov 24 passing baseline (v16, no gripper):** `~/arm_logs/gravity_20261124_004236.yaml`, and `config/calib/arm01/2026-11-24_v16.yaml`.
- **Runs with the gripper:** `~/arm_logs/gravity_20261126_211139.yaml` (fit-masses), `_212756` (fit-tool sweep), `_214352` (fit-tool static), `_215038` (forced v17 write). Session MCAPs are alongside in `~/arm_logs/`.
- **Code:** `arm_stack/calib/gravity.py` (the fit, `--fit-tool`, `--static`, `--from-data`), `arm_stack/control/float_mode.py`, `config/arms/arm01.yaml`, `urdf/arm01/arm01.urdf`.
- **Gripper config:** `gripper:` in `arm01.yaml`. Cap `max_torque_permille: 400` (2.5 Nm), `close_direction: 1`. The gripper stops are in `config/arms/arm01_show.yaml`.

## Suggested first steps

1. Reproduce the delta analysis (the gripper run minus Nov 24, at the same poses) from the saved YAMLs, with no arm motion, and look hard at J5.
2. Decide whether `arm kt` (torque-constant measurement) or a URDF wrist check comes first.
3. Then one clean `arm gravity --fit-tool` run, with the user watching for shake.
