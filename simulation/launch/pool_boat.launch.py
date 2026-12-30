"""Басейновий катер (друга версія: 2 підводні гвинти, поворот різницею тяги) на воді: Gazebo Sim + ros_gz_bridge.

    ros2 launch ~/simulation/launch/pool_boat.launch.py                      # квадрат 10x10 м, шум, EKF, PID, лог
    ros2 launch ~/simulation/launch/pool_boat.launch.py mode:=rth            # туди, потім повернення по GPS
    ros2 launch ~/simulation/launch/pool_boat.launch.py mode:=rth_replay     # туди, розворот, повернення як у прошивці
    ros2 launch ~/simulation/launch/pool_boat.launch.py mode:=turn180        # розвороти на 180° (алгоритм прошивки)
    ros2 launch ~/simulation/launch/pool_boat.launch.py mode:=manual         # пульт, h - повернення додому
    ros2 launch ~/simulation/launch/pool_boat.launch.py mode:=steps          # стрибки уставок для PID
    ... rviz:=true                                         # + жива карта: справжній шлях, EKF, точки GPS, дім
    ... gui:=false  seed:=3  tag:=мій_прогін
    ... current:=0.2 current_dir:=90 wind:=0.1 wind_gust:=0.1     # течія / вітер
    ... right_gain:=0.4                                            # правий мотор слабкий, як у басейні 11.12
    ... mag_motor:=60                                              # компас бреше від струмів моторів
    ... gps_outage_start:=40 gps_outage_dur:=300                   # GPS зникає
    ... kp:=0.02 ki:=0.008 kd:=0.005                               # PID курсу (одиниці прошивки)
Графіки: python3 ~/simulation/scripts/pool_boat/pv_plot.py
"""
import os
import shutil
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, 'worlds', 'water_pool_boat.sdf')
BRIDGE_CONFIG = os.path.join(ROOT, 'config', 'bridge_pool_boat.yaml')
SCRIPTS = os.path.join(ROOT, 'scripts', 'pool_boat')

CONTROLLER_ARGS = ['u_ref', 'size', 'seed', 'lookahead', 'rth_time', 'start_delay', 'crab', 'rth_path',
                   'kp', 'ki', 'kd', 'speed_kp', 'speed_ki']
SENSOR_ARGS = ['seed', 'gps_sigma', 'gps_corr', 'gps_rate', 'gps_outage_start', 'gps_outage_dur', 'compass_sigma',
               'mag_offset', 'mag_motor', 'gyro_sigma', 'gyro_bias', 'gyro_bias_rw']
KF_ARGS = ['gps_sigma', 'compass_sigma', 'gyro_sigma', 'thrust_scale', 'estimate_current']
ACT_ARGS = ['seed', 'left_gain', 'right_gain', 'current', 'current_dir', 'wind', 'wind_dir', 'wind_gust', 'wind_tau']
NOT_FLOAT = {'seed': int, 'crab': bool, 'rth_path': bool, 'estimate_current': bool}


def script(name, *params):
    args = ['-p', 'use_sim_time:=true']
    for p in params:
        args += ['-p', p]
    return ExecuteProcess(cmd=[sys.executable, os.path.join(SCRIPTS, name), '--ros-args', *args], output='screen')


def given(context, names):
    """Задані launch-аргументи -> параметри ROS (числа - дробові, щоб ROS не прочитав 5 як int)."""
    out = []
    for name in names:
        value = LaunchConfiguration(name).perform(context)
        if not value:
            continue
        kind = NOT_FLOAT.get(name, float)
        if kind is bool:
            value = 'true' if value.lower() in ('1', 'true', 'yes') else 'false'
        else:
            value = kind(float(value)) if kind is int else float(value)
        out.append(f'{name}:={value}')
    return out


def launch_gz(context):
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    gz_args = f'-r {WORLD}' if gui else f'-r -s {WORLD}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def teleop_window():
    cmd = (f'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", 0)}; '
           f'python3 {os.path.join(SCRIPTS, "pv_teleop.py")} || read -p "teleop впав - Enter, щоб закрити"')
    if shutil.which('gnome-terminal'):
        term = ['gnome-terminal', '--title=Басейновий катер: пульт', '--', 'bash', '-c', cmd]
    else:
        term = ['xterm', '-T', 'Басейновий катер: пульт', '-e', 'bash', '-c', cmd]
    return ExecuteProcess(cmd=term, output='screen')


def follow_camera(context):
    """Камера Gazebo їде за катером (сервіс CameraTracking GUI; повторюємо, доки GUI не підніметься)."""
    if LaunchConfiguration('gui').perform(context).lower() != 'true':
        return []
    cmd = ('for i in $(seq 60); do sleep 1; '
           'gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 1000 '
           '--req \'data: "pool_boat"\' 2>/dev/null | grep -q true && break; done; '
           'gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 1000 '
           '--req \'x: -1.6, y: -1.2, z: 1.1\' >/dev/null 2>&1')
    return [ExecuteProcess(cmd=['bash', '-c', cmd], output='log')]


def launch_rviz(context):
    if LaunchConfiguration('rviz').perform(context).lower() != 'true':
        return []
    return [script('pv_viz.py'),
            Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(ROOT, 'config', 'pool_boat.rviz')],
                 parameters=[{'use_sim_time': True}], output='log')]


def launch_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    use_gt = LaunchConfiguration('use_gt').perform(context).lower() == 'true'
    tag = LaunchConfiguration('tag').perform(context) or mode
    nodes = [script('pv_actuator.py', *given(context, ACT_ARGS)),
             script('pv_sensors.py', *given(context, SENSOR_ARGS)),
             script('pv_kf.py', *given(context, KF_ARGS)),
             script('pv_logger.py', f'tag:={tag}'),
             script('pv_controller.py', f'mode:={mode}', f'use_gt:={use_gt}', *given(context, CONTROLLER_ARGS))]
    if mode == 'manual':
        nodes.append(teleop_window())
    return nodes


def generate_launch_description():
    all_args = dict.fromkeys(CONTROLLER_ARGS + SENSOR_ARGS + KF_ARGS + ACT_ARGS)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false', description='карта RViz: GPS, EKF, справжній шлях'),
        DeclareLaunchArgument('auto', default_value='true', description='шум + EKF + автопілот + логер'),
        DeclareLaunchArgument('mode', default_value='square',
                              description='square circle figure8 zigzag random steps rth rth_replay turn180 manual'),
        DeclareLaunchArgument('tag', default_value='', description="ім'я логу; порожньо - як mode"),
        DeclareLaunchArgument('use_gt', default_value='false', description='регулятор по ground truth замість EKF'),
        *[DeclareLaunchArgument(name, default_value='', description='порожньо - значення вузла за замовчуванням')
          for name in all_args],
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(ROOT, 'models')),
        OpaqueFunction(function=launch_gz),
        OpaqueFunction(function=follow_camera),
        OpaqueFunction(function=launch_rviz),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': BRIDGE_CONFIG, 'use_sim_time': True}], output='screen'),
        GroupAction(condition=IfCondition(LaunchConfiguration('auto')),
                    actions=[OpaqueFunction(function=launch_nodes)]),
    ])
