#!/usr/bin/env python3
"""Closed-loop MPC walk: walk_closed with force estimation, force control and odometry.

stair:=h5_d30 gives the MPC the body reference for corgi_sim's
Corgi_ABAD_stair_h5_d30.wbt (5 cm risers, 30 cm treads, 3 steps from
x = 0.6 m); it needs state_source:=sim_driver. Default none (flat).
"""

import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _boolean(value, name):
    if value.lower() in ('true', '1'):
        return True
    if value.lower() in ('false', '0'):
        return False
    raise ValueError(f'{name} must be true or false')


def _setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    environment = get('environment')
    state_source = get('state_source')
    if environment not in ('sim', 'real'):
        raise ValueError('environment must be sim or real')
    if state_source not in ('odom_legacy', 'sim_driver', 'esekf'):
        raise ValueError('state_source must be odom_legacy, sim_driver or esekf')
    if state_source != 'odom_legacy' and environment != 'sim':
        raise ValueError(f'state_source:={state_source} requires environment:=sim')
    contact = get('contact')
    if contact not in ('timing', 'sim', 'gmo'):
        raise ValueError('contact must be timing, sim or gmo')
    if contact != 'timing' and environment != 'sim':
        raise ValueError(f'contact:={contact} requires environment:=sim')
    position = get('position')
    if position != 'state' and not (position == 'sim' and state_source == 'esekf'):
        raise ValueError('position must be state, or sim with state_source:=esekf')
    time_arg = get('use_sim_time')
    use_sim_time = environment == 'sim' if time_arg == 'auto' else _boolean(time_arg, 'use_sim_time')
    if use_sim_time != (environment == 'sim'):
        raise ValueError('use_sim_time must match environment for force control and estimation')

    params = [{'use_sim_time': use_sim_time}]
    mpc_params = [{'use_sim_time': use_sim_time, 'state_source': state_source,
                   'position_source': position, 'contact_source': contact}]
    stair = get('stair')
    if stair != 'none':
        match = re.fullmatch(r'h(\d+)_d(\d+)', stair)
        if not match:
            raise ValueError('stair must be none or look like h5_d30 (riser cm, tread cm)')
        if state_source != 'sim_driver' and position != 'sim':
            raise ValueError('stair:= needs state_source:=sim_driver or position:=sim')
        mpc_params.append({'stair.riser': int(match.group(1)) / 100.0,
                           'stair.tread': int(match.group(2)) / 100.0})
    params_file = get('params_file')
    if params_file:
        mpc_params.append(params_file)

    actions = []
    if state_source == 'odom_legacy':
        # Legacy odometry: body position, velocity and hip height. With
        # state_source:=sim_driver the controller reads the simulator instead,
        # so these nodes are not started.
        actions += [
            Node(package='corgi_odometry_legacy', executable='corgi_odometry_legacy',
                 name='corgi_odometry_legacy', output='screen', parameters=params),
            Node(package='corgi_odometry_legacy', executable='corgi_z_position_legacy',
                 name='corgi_z_position_legacy', output='screen', parameters=params),
        ]
    if state_source == 'esekf' or contact == 'gmo':
        # GMO contact and the ES-EKF, on speeds taken from the angles as an
        # encoder gives them. Its odom -> base_link must not mix with the
        # simulator's true one on /tf.
        actions += [
            Node(package='corgi_odometry', executable='corgi_leg_odom',
                 name='corgi_leg_odom', output='screen',
                 parameters=params + [{'config': 'sim_abad', 'rates_from_angles': True}],
                 remappings=[('/tf', '/ekf/tf')]),
        ]
    actions += [
        Node(package='corgi_force_estimation', executable='force_estimation_node',
             name='force_estimation_node', output='screen', parameters=params),
        Node(package='corgi_force_control', executable='force_control_node',
             name='force_control_node', output='screen', parameters=params),
        Node(package='corgi_mpc', executable='walk_closed', name='corgi_mpc',
             output='screen', parameters=mpc_params),
    ]
    if environment == 'real':
        actions.append(Node(package='corgi_imu', executable='imu_node', name='imu_node',
                            output='screen', parameters=params))
    return actions


def generate_launch_description():
    defaults = (
        ('environment', 'sim', 'sim or real'),
        ('state_source', 'odom_legacy', 'odom_legacy, sim_driver (simulator ground truth) or esekf '
         '(estimated state from corgi_odometry and the legs; simulation)'),
        ('position', 'state', 'state (as state_source), or sim: true position with state_source:=esekf (stairs)'),
        ('contact', 'timing', 'touchdown by timing, sim: contact events from /sim/leg_contact, '
         'or gmo: timing with measured contact'),
        ('use_sim_time', 'auto', 'auto (follows environment), true or false'),
        ('stair', 'none', 'none, or hXX_dYY to match corgi_sim Corgi_ABAD_stair_hXX_dYY.wbt'),
        ('params_file', '', 'optional YAML with walk_closed parameters (gait, gains, stop)'),
    )
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, description in defaults),
        OpaqueFunction(function=_setup),
    ])
