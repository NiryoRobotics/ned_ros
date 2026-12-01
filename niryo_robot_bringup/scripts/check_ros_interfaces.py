#!/usr/bin/env python3
"""
Checks config/ros_interfaces.json against the running stack.
Exits with 1 when an entry expected on this robot is not on the graph or has another type.
"""
import argparse
import json
import os
import socket
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import rosgraph
import rospkg
import rospy
import rosservice

from niryo_robot_bringup.ros_interfaces_checker import check
from niryo_robot_python_ros_wrapper.ros_wrapper import NiryoRosWrapper

RETRY_PERIOD = 5.0


def read_graph():
    """
    Services and topics of the master with their types, and the param names.
    A service whose node doesn't answer gets the type '?'.
    """
    master = rosgraph.Master('/check_ros_interfaces')
    _, _, services = master.getSystemState()

    def service_type(name):
        try:
            return name, rosservice.get_service_type(name) or '?'
        except Exception:
            return name, '?'

    with ThreadPoolExecutor(max_workers=8) as pool:
        service_types = dict(pool.map(service_type, sorted(name for name, _ in services)))
    return service_types, dict(master.getTopicTypes()), master.getParamNames()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dictionary',
                        default=os.path.join(rospkg.RosPack().get_path('niryo_robot_bringup'),
                                             'config',
                                             'ros_interfaces.json'),
                        help='dictionary to check (default: the installed one)')
    parser.add_argument('--timeout',
                        type=float,
                        default=60.0,
                        help='seconds during which the graph is read again while there are differences')
    args = parser.parse_args(rospy.myargv(sys.argv)[1:])

    # The stack may still be starting, as in the CI job that launches it in the background
    while not rosgraph.is_master_online():
        time.sleep(1.0)
    rospy.init_node('check_ros_interfaces', anonymous=True)
    NiryoRosWrapper.wait_for_nodes_initialization()
    simulation = bool(rospy.get_param('/niryo_robot/simulation_mode', False))
    hardware_version = rospy.get_param('/niryo_robot/hardware_version')

    with open(args.dictionary) as dictionary_file:
        dictionary = json.load(dictionary_file)

    socket.setdefaulttimeout(3.0)
    deadline = time.monotonic() + args.timeout
    while True:
        problems = check(dictionary, hardware_version, simulation, *read_graph())
        if not problems or time.monotonic() > deadline or rospy.is_shutdown():
            break
        time.sleep(RETRY_PERIOD)

    for problem in problems:
        print(problem)
    print(f'{args.dictionary} on {hardware_version} (simulation: {simulation}): '
          f'{len(problems)} difference(s) with the ROS graph')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
