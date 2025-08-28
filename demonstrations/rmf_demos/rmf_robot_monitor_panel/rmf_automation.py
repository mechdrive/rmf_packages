#!/usr/bin/env python3

import subprocess
import time

FLEET_NAME = 'tinyRobot'

if __name__ == '__main__':
    # 1. Run 4 delivery commands, 1 second apart
    delivery_cmds = [
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_delivery', '-p', 'pick_4', '-ph', 'pick4', '-d', 'drop_1', '-dh', 'drop1', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_delivery', '-p', 'pick_3', '-ph', 'pick3', '-d', 'drop_2', '-dh', 'drop2', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_delivery', '-p', 'pick_2', '-ph', 'pick2', '-d', 'drop_3', '-dh', 'drop3', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_delivery', '-p', 'pick_1', '-ph', 'pick1', '-d', 'drop_4', '-dh', 'drop4', '--use_sim_time'],
    ]
    for cmd in delivery_cmds:
        print(f"Running: {' '.join(cmd)}")
        subprocess.Popen(cmd)
        time.sleep(1)

    # 2. Wait 1 minute
    print("Waiting 1 minute before starting patrol commands...")
    time.sleep(60)

    # 3. Run patrol for rgv1
    patrol_cmds = [
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_patrol', '-R', 'rgv1', '-F', FLEET_NAME, '-p', 'p0', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_patrol', '-R', 'rgv2', '-F', FLEET_NAME, '-p', 'p1', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_patrol', '-R', 'rgv3', '-F', FLEET_NAME, '-p', 'p2', '--use_sim_time'],
        ['ros2', 'run', 'rmf_demos_tasks', 'dispatch_patrol', '-R', 'rgv4', '-F', FLEET_NAME, '-p', 'p3', '--use_sim_time'],
    ]
    # rgv1 patrol
    print(f"Running: {' '.join(patrol_cmds[0])}")
    subprocess.Popen(patrol_cmds[0])
    # rgv2, rgv3, rgv4 patrols, 3 seconds apart
    for cmd in patrol_cmds[1:]:
        time.sleep(3)
        print(f"Running: {' '.join(cmd)}")
        subprocess.Popen(cmd) 