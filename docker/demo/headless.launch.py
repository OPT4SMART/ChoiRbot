"""Headless versions of the ChoiRbot example launch files.

Same robots, graphs, seeds and initial positions as choirbot_examples/launch/<scenario>.launch.py,
with these changes so that the demo runs in a container without a display:
  * no rviz2 / marker nodes,
  * gzserver (no Gazebo client) instead of `gazebo`,
  * no `xterm -hold -e` prefixes (task assignment),
  * a monitor node (choirbot_monitor.py) that measures convergence and prints the result
    (not for taskassignment, which is checked from the task table log by run_demo.sh).

Usage: ros2 launch headless.launch.py scenario:=<containment|mpc|formationcontrol|taskassignment>
       [N:=<robots>] [seed:=<seed>] [duration:=<s>]
"""
import os
import sys

import numpy as np
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

DEFAULTS = {
    'containment': {'N': 6, 'seed': 3},
    'mpc': {'N': 4, 'seed': 10},
    'formationcontrol': {'N': 6, 'seed': 5},
    'taskassignment': {'N': 4, 'seed': 3},
}


def parse_args():
    args = {'scenario': 'containment', 'duration': '60', 'L': '3'}
    for arg in sys.argv:
        if ':=' in arg:
            key, value = arg.split(':=', 1)
            args[key] = value
    scenario = args['scenario']
    args['N'] = int(args.get('N', DEFAULTS[scenario]['N']))
    args['seed'] = int(args.get('seed', DEFAULTS[scenario]['seed']))
    return args


def monitor(script_dir, scenario, n, duration, side=3.0):
    return ExecuteProcess(
        cmd=['python3', os.path.join(script_dir, 'choirbot_monitor.py'), '--ros-args',
             '-p', 'scenario:=' + scenario, '-p', 'N:={}'.format(n),
             '-p', 'duration:={}'.format(float(duration)), '-p', 'L:={}'.format(float(side)),
             '-p', 'out_dir:=' + os.environ.get('DEMO_OUT_DIR', '')],
        output='screen')


def gazebo_server():
    return [
        ExecuteProcess(cmd=['gzserver', '-s', 'libgazebo_ros_factory.so'], output='screen'),
        TimerAction(period=5.0, actions=[ExecuteProcess(
            cmd=['ros2', 'param', 'set', '/gazebo', 'use_sim_time', 'true'], output='screen')]),
    ]


def spawner(i, position):
    return Node(package='choirbot_examples', executable='choirbot_turtlebot_spawner', output='screen',
                parameters=[{'namespace': 'agent_{}'.format(i), 'position': position}])


def containment(n, seed):
    from disropt.utils.graph_constructor import binomial_random_graph
    adj = binomial_random_graph(n, p=0.2, seed=seed)
    pos = np.zeros((n, 3))
    pos[:, 0:2] = np.random.randint(-3, 3, (n, 2))
    nodes = []
    for i in range(n):
        ns = 'agent_{}'.format(i)
        nodes.append(Node(
            package='choirbot_examples', executable='choirbot_containment_guidance', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'N': n,
                                       'in_neigh': np.nonzero(adj[:, i])[0].tolist(),
                                       'out_neigh': np.nonzero(adj[i, :])[0].tolist(),
                                       'is_leader': i < n / 2}]))
        nodes.append(Node(
            package='choirbot_examples', executable='choirbot_containment_integrator', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'init_pos': pos[i, :].tolist()}]))
    return nodes


def mpc(n, seed):
    from disropt.utils.graph_constructor import ring_graph
    np.random.seed(seed)
    adj = ring_graph(n)
    adj[:, 0] = 1
    pos = np.zeros((n, 3))
    pos[:, 0] = np.random.uniform(5, 5.5, n)
    nodes = []
    for i in range(n):
        ns = 'agent_{}'.format(i)
        nodes.append(Node(
            package='choirbot_examples', executable='choirbot_mpc_guidance', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'N': n,
                                       'in_neigh': np.nonzero(adj[:, i])[0].tolist(),
                                       'out_neigh': np.nonzero(adj[i, :])[0].tolist()}]))
        nodes.append(Node(
            package='choirbot_examples', executable='choirbot_mpc_integrator', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'init_pos': pos[i, :].tolist()}]))
    return nodes


def formationcontrol(n, seed, side):
    np.random.seed(seed)
    adj = np.array([[(i + j) % 2 for j in range(6)] for i in range(6)])
    weights = np.array([
        [0, side, 0, 2 * side, 0, side],
        [side, 0, side, 0, 2 * side, 0],
        [0, side, 0, side, 0, 2 * side],
        [2 * side, 0, side, 0, side, 0],
        [0, 2 * side, 0, side, 0, side],
        [side, 0, 2 * side, 0, side, 0]])
    a = side / 2
    b = np.sqrt(3) * a
    pos = np.array([[-b, a, 0], [0, 2.0 * a, 0], [b, a, 0], [b, -a, 0], [0, -2.0 * a, 0], [-b, -a, 0]])
    pos += np.random.uniform(-side / 3, side / 3, (6, 3))
    robots, spawners = [], []
    for i in range(n):
        ns = 'agent_{}'.format(i)
        robots.append(Node(
            package='choirbot_examples', executable='choirbot_formationcontrol_guidance', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'N': n,
                                       'in_neigh': np.nonzero(adj[:, i])[0].tolist(),
                                       'out_neigh': np.nonzero(adj[i, :])[0].tolist(),
                                       'weights': weights[i, :].tolist()}]))
        robots.append(Node(
            package='choirbot_examples', executable='choirbot_formationcontrol_controller', output='screen',
            namespace=ns, parameters=[{'agent_id': i}]))
        spawners.append(spawner(i, pos[i, :].tolist()))
    return spawners + gazebo_server() + [TimerAction(period=10.0, actions=robots)]


def taskassignment(n, seed):
    from disropt.utils.graph_constructor import binomial_random_graph
    adj = binomial_random_graph(n, 0.2, seed=seed)
    pos = np.zeros((n, 3))
    pos[:, 0:2] = np.random.randint(-3, 3, (n, 2))
    robots = [Node(package='choirbot_examples', executable='choirbot_taskassignment_table',
                   output='screen', parameters=[{'N': n}])]
    spawners = []
    for i in range(n):
        ns = 'agent_{}'.format(i)
        robots.append(Node(
            package='choirbot_examples', executable='choirbot_taskassignment_guidance', output='screen',
            namespace=ns, parameters=[{'agent_id': i, 'N': n,
                                       'in_neigh': np.nonzero(adj[:, i])[0].tolist(),
                                       'out_neigh': np.nonzero(adj[i, :])[0].tolist()}]))
        robots.append(Node(
            package='choirbot_examples', executable='choirbot_taskassignment_planner', output='screen',
            namespace=ns, parameters=[{'agent_id': i}]))
        robots.append(Node(
            package='choirbot_examples', executable='choirbot_taskassignment_controller', output='screen',
            namespace=ns, parameters=[{'agent_id': i}]))
        spawners.append(spawner(i, pos[i, :].tolist()))
    return spawners + gazebo_server() + [TimerAction(period=10.0, actions=robots)]


def generate_launch_description():
    args = parse_args()
    scenario, n, seed = args['scenario'], args['N'], args['seed']
    script_dir = os.path.dirname(os.path.realpath(__file__))
    get_package_share_directory('choirbot_examples')  # fail early if the workspace is not sourced
    if scenario == 'containment':
        actions = containment(n, seed) + [monitor(script_dir, scenario, n, args['duration'])]
    elif scenario == 'mpc':
        actions = mpc(n, seed) + [monitor(script_dir, scenario, n, args['duration'])]
    elif scenario == 'formationcontrol':
        side = float(args['L'])
        actions = formationcontrol(n, seed, side) + [
            monitor(script_dir, scenario, n, args['duration'], side)]
    elif scenario == 'taskassignment':
        actions = taskassignment(n, seed)
    else:
        raise ValueError('unknown scenario ' + scenario)
    return LaunchDescription(actions)
