# humanoid_embedded_control

The on-robot, real-time control workspace for WBC of the WiscoHumanoids humanoid: EtherCAT drives, ros2_control and the
controllers, the `arm` tools, and the MuJoCo mirror. It runs Arm V1 (the 7-DOF test arm) from the Orange Pi 5 Plus (RK3588, PREEMPT_RT, Ubuntu Noble, ROS 2 Jazzy) as the real-time computer / EtherCAT Master.
Formerly `wisco_ethercat_ros2_hw` (that repo's history is kept under `src/wisco_ethercat_ros2_hw`). The wider robot
software (autonomy, training, simulation) belongs in `wiscohumanoids/robot`.

| Path | What it is | Where it runs |
|---|---|---|
| `src/wisco_ethercat_ros2_hw/` | ros2_control hardware interface, controllers, `arm` CLI, calibration, configs. Start with its README and `ROADMAP.md`. | laptop and Pi |
| `src/ethercat_driver_ros2/` | vendored copy of ICube's driver: upstream v2.0.0 (jazzy/main `8900c04`) plus our wisco patches (DC-sync monotonic clock, fail-on-bus-loss, mode-5 target passthrough). Edit it here like any other folder. | laptop and Pi |
| `src/wisco_mujoco/` | MuJoCo mirror of arm01 and the Quest teleop scaffold | laptop only |
| `records/drives/` | MyActuator ESI (`MT-Device_260424.xml`) and drive EEPROM dumps (`sii_*.bin`, read 2026-11-16) | reference |
| `records/arm01/` | calibration angles and torque test results | reference |
| `notes/` | handoff notes from earlier working sessions | reference |

## Clone and build

```bash
git clone <this repo> ~/Code/humanoid_embedded_control
cd ~/Code/humanoid_embedded_control
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

On the Pi, build only the real-time side (skips `wisco_mujoco`):

```bash
colcon build --symlink-install --packages-up-to wisco_ethercat_ros2_hw
```

The IgH EtherCAT master must be installed on the machine that talks to the drives; see
`src/wisco_ethercat_ros2_hw/README.md`.

### ethercat_driver_ros2 vendored driver

`src/ethercat_driver_ros2` keeps its full history (imported with `git subtree` from the `li21rich/ethercat_driver_ros2`
fork at `610ed49`, which is now archived). Our changes on top of upstream v2.0.0 can always be listed with
`git log 8900c04..610ed49` (two commits).

**Fail-on-bus-loss changes behavior.** Upstream keeps returning OK from `read()` when slaves go offline. Ours returns an
error after 20 consecutive incomplete-working-counter cycles (`kMaxIncompleteCycles` in `ethercat_bus_manager.hpp`),
counted only once the domain has been complete. ros2_control then stops the hardware and the drives disable, so the arm
drops if it isn't at rest. Not yet tested on hardware. Upstream main only reports the working counter as a diagnostic
WARN, and its master refactor moved this code, so pulling main will conflict here and the check has to be redone.

To pull a newer upstream release later:

```bash
git subtree pull --prefix=src/ethercat_driver_ros2 https://github.com/ICube-Robotics/ethercat_driver_ros2.git <tag-or-branch>
```

