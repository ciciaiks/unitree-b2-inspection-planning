"""B2 industrial yard with selectable obstacle cases and a matching static map."""
import os
from datetime import datetime
from math import pi
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

CASES = {
    'encounter': ('dyn_',),
    'encounter_dynamic': ('dyn_worker_', 'dyn_forklift'),
    'encounter_static': ('dyn_pallet_', 'dyn_work_'),
    'clear': (),
    'static': ('dyn_pallet_', 'dyn_work_'),
    'pedestrian': ('dyn_worker_',),
    'forklift': ('dyn_forklift',),
    'dynamic': ('dyn_worker_', 'dyn_forklift'),
    'full': ('dyn_',),
}

# Model, target station (1..4), start pose, distance along local X, speed.
# At rest the three moving models are outside the normal patrol corridor.
TRIALS = [
    ('dyn_pallet_west', 1, -12.25, 2.60, .17, 0, 0),
    ('dyn_worker_west', 2, -6.5, -.50, pi/2, 6.8, .5),
    ('dyn_work_barrier', 2, 7.20, 2.95, -.12, 0, 0),
    ('dyn_worker_east', 3, 13.4, -1.65, 0, 8.4, .5),
    ('dyn_forklift', 4, 3.4, -15.5, pi/2, 10.5, 1.0),
    ('dyn_pallet_south', 4, -3.8, -8.50, -.28, 0, 0),
]


def configure_encounters(world, report):
    plugin = ET.SubElement(world, 'plugin', name='encounters', filename='libb2_encounters.so')
    ET.SubElement(plugin, 'report').text = str(report)
    for name, station, x, y, yaw, travel, speed in TRIALS:
        model = world.find(f"model[@name='{name}']")
        if model is None:
            continue
        model.find('pose').text = f'{x} {y} 0 0 0 {yaw}'
        if travel:
            model.remove(model.find('plugin'))
        shape = model.find('link/collision/geometry')
        if shape.find('box') is not None:
            width, depth, _ = map(float, shape.findtext('box/size').split())
            hx, hy = width/2, depth/2
        else:
            hx, hy = float(shape.findtext('cylinder/radius')), 0
        trial = ET.SubElement(plugin, 'trial')
        for key, val in dict(model=name, station=station, length=travel, speed=speed,
                             hx=hx, hy=hy).items():
            ET.SubElement(trial, key).text = str(val)


def tune_avoidance(data):
    for name in ('local_costmap', 'global_costmap'):
        cm = data[name][name]['ros__parameters']
        cm['footprint_padding'] = .11
        cm['inflation_layer'].update(inflation_radius=.90, cost_scaling_factor=3.2)
        cm['obstacle_layer']['scan'].update(inf_is_valid=True,
                                            obstacle_max_range=4.5, raytrace_max_range=6.5)
    data['local_costmap']['local_costmap']['ros__parameters'].update(width=8, height=8)
    control = data['controller_server']['ros__parameters']
    control['progress_checker']['movement_time_allowance'] = 24.0
    follow = control['FollowPath']
    follow['critics'].insert(follow['critics'].index('BaseObstacle'), 'ObstacleFootprint')
    follow.update({'ObstacleFootprint.scale': .12, 'BaseObstacle.scale': .16,
                   'PathAlign.scale': 24.0, 'PathDist.scale': 24.0,
                   'GoalAlign.scale': 16.0, 'sim_time': 2.0})


def prepare(share, dest, case, local_only, report=None, predictive=False):
    tree = ET.parse(share / 'worlds/factory_v2.world')
    world = tree.getroot().find('world')
    for model in world.findall('model'):
        name = model.get('name')
        if name.startswith('dyn_') and not name.startswith(CASES[case]):
            world.remove(model)
    if case.startswith('encounter'):
        configure_encounters(world, report or dest / 'events.csv')
    scene = dest / 'factory_v2.world'
    tree.write(scene, encoding='utf-8', xml_declaration=True)
    params = share / 'config/nav2_params_sim.yaml'
    if local_only or predictive:
        data = yaml.safe_load(params.read_text(encoding='utf-8'))
        if predictive:
            tune_avoidance(data)
        if local_only:
            data['global_costmap']['global_costmap']['ros__parameters']['plugins'].remove('obstacle_layer')
        params = dest / 'nav2_run.yaml'
        params.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return scene, params


def start(context, scratch):
    share = Path(get_package_share_directory('b2_gazebo'))
    case = LaunchConfiguration('scenario').perform(context)
    mode = LaunchConfiguration('avoidance').perform(context)
    os.environ['B2_AVOIDANCE'] = mode
    local_only = LaunchConfiguration('local_only').perform(context) == 'true'
    report = None
    if case.startswith('encounter'):
        folder = Path(LaunchConfiguration('report_dir').perform(context)).expanduser().resolve()
        folder.mkdir(parents=True, exist_ok=True)
        report = folder / (case + '_' + mode + datetime.now().strftime('_%Y%m%d_%H%M%S_%f.csv'))
        print(f'[B2] 避障事件记录 {report}', flush=True)
    world, params = prepare(share, Path(scratch.name), case, local_only, report, mode == 'predictive')
    os.environ['B2_MODEL'] = 'walkik'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/inspection.launch.py')),
        launch_arguments={
            'world': str(world),
            'map': str(share / 'maps/factory_v2.yaml'),
            'params_file': str(params),
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'start_patrol': LaunchConfiguration('start_patrol'),
            'loops': LaunchConfiguration('loops'),
        }.items())]


def generate_launch_description():
    # Keep the directory alive for the entire launch, including late lifecycle starts.
    scratch = tempfile.TemporaryDirectory(prefix='b2_factory_')
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='encounter', choices=list(CASES)),
        DeclareLaunchArgument('avoidance', default_value='predictive', choices=['baseline', 'predictive']),
        DeclareLaunchArgument('report_dir', default_value='~/b2_patrol_logs'),
        DeclareLaunchArgument('local_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('start_patrol', default_value='true'),
        DeclareLaunchArgument('loops', default_value='1'),
        OpaqueFunction(function=start, args=[scratch]),
    ])
