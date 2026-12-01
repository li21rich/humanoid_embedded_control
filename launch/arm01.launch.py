"""Bring up arm01, the 7-DOF test arm, on EtherCAT or mock hardware.

Same steps as test_bench.launch.py (it is included with arm01 defaults):
description urdf/arm01/arm01.ros2_control.xacro, joint table
config/arms/arm01.yaml (control_mode: arm, so the ArmController runs Mode P /
Mode T at 100 Hz by default), and the newest calibration version for arm01 if one exists.

  ros2 launch wisco_ethercat_ros2_hw arm01.launch.py
  ros2 launch wisco_ethercat_ros2_hw arm01.launch.py use_mock_hardware:=true
  ros2 launch wisco_ethercat_ros2_hw arm01.launch.py calibration_file:=/path/to/2026-11-14_v3.yaml
  ros2 launch wisco_ethercat_ros2_hw arm01.launch.py calib_version:=18

calib_version:=N loads version N of config/calib/arm01 instead of the newest; give every
`arm` command in that session the same `--calib-version N` (they refuse a mismatch).

With enable_motion:=true the arm first moves slowly (0.25 rad/s) to the hanging rest
pose (`arm rest`: J1 +90 deg, the rest 0) and then holds there; go_to_rest:=false holds wherever it is instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

from wisco_ethercat_ros2_hw.calibration_files import _VERSION, calibration_versions

PACKAGE = 'wisco_ethercat_ros2_hw'


def calib_dir(share):
    config_dir = os.path.dirname(os.path.dirname(os.path.realpath(
        os.path.join(share, 'config', 'arms', 'arm01.yaml'))))
    return os.path.join(config_dir, 'calib', 'arm01')


def latest_calibration(share):
    files = calibration_versions(calib_dir(share))
    return files[-1] if files else ''


def pinned_calibration(share, version):
    for path in calibration_versions(calib_dir(share)):
        if int(_VERSION.fullmatch(os.path.basename(path))[1]) == int(version):
            return path
    raise RuntimeError('calib_version:=%s: no such version in %s' % (version, calib_dir(share)))


def generate_launch_description():
    share = get_package_share_directory(PACKAGE)
    passthrough = {
        'description': 'urdf/arm01/arm01.ros2_control.xacro',
        'joints_file': os.path.join(share, 'config', 'arms', 'arm01.yaml'),
        'calibration_file': latest_calibration(share),
        'control_mode': '',
        'mit': 'false',          # Mode T in the drive MIT mode (5); see modes.md
        'update_rate': '250',    # 1 kHz made RMD-X drives randomly stop taking RxPDO data (target ignored while enabled), 2026-11-24
        'joint_state_rate': '50',
        'command_timeout': '0.05',
        'use_mock_hardware': 'false',
        'enable_motion': 'false',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in passthrough.items()]
    args.append(DeclareLaunchArgument('calib_version', default_value='',
                                      description='load this calibration version instead of the newest'))
    args.append(DeclareLaunchArgument('go_to_rest', default_value='true',
                                      description='with enable_motion: move to the hanging rest pose first'))
    def setup(context):
        version = LaunchConfiguration('calib_version').perform(context).strip()
        launch_args = {k: LaunchConfiguration(k) for k in passthrough}
        if version:
            launch_args['calibration_file'] = pinned_calibration(share, version)
        calib = launch_args['calibration_file']
        calib = calib if isinstance(calib, str) else calib.perform(context)
        # the rest move checks its calibration against the controller's: give it the same version
        match = _VERSION.fullmatch(os.path.basename(calib)) if calib else None
        pin = ['--calib-version', match[1]] if match and calib != latest_calibration(share) else []
        include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'test_bench.launch.py')),
            launch_arguments=launch_args.items())
        rest = ExecuteProcess(
            cmd=['ros2', 'run', PACKAGE, 'arm', 'rest', '--no-log',
                 '--arm', LaunchConfiguration('joints_file')] + pin,
            output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_motion'), "' == 'true' and '",
                LaunchConfiguration('go_to_rest'), "' == 'true' and '",
                LaunchConfiguration('use_mock_hardware'), "' != 'true'"])))
        # on a drive fault: reset the drive once and move to rest (arm_stack/hw/guard.py)
        guard = ExecuteProcess(
            cmd=['ros2', 'run', PACKAGE, 'arm', 'guard',
                 '--arm', LaunchConfiguration('joints_file')] + pin,
            output='screen',
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_motion'), "' == 'true' and '",
                LaunchConfiguration('use_mock_hardware'), "' != 'true'"])))
        return [include, rest, guard]

    return LaunchDescription(args + [OpaqueFunction(function=setup)])
