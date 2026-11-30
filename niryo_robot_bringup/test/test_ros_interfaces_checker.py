#!/usr/bin/env python3
import unittest

from niryo_robot_bringup.ros_interfaces_checker import check, live_interfaces

SERVICE = {'namespace': '/niryo_robot/tools/open_gripper', 'type': 'tools_interface/ToolCommand'}
TOPIC = {'namespace': '/joint_states', 'type': 'sensor_msgs/JointState'}
ACTION = {'namespace': '/niryo_robot_arm_commander/robot_action', 'type': 'niryo_robot_arm_commander/RobotMoveAction'}
PARAM = {'namespace': '/niryo_robot/hardware_version'}


def action_topics(namespace, action_type):
    return {
        f'{namespace}/goal': f'{action_type}Goal',
        f'{namespace}/cancel': 'actionlib_msgs/GoalID',
        f'{namespace}/status': 'actionlib_msgs/GoalStatusArray',
        f'{namespace}/feedback': f'{action_type}Feedback',
        f'{namespace}/result': f'{action_type}Result',
    }


def catalog(**sections):
    result = {'services': {}, 'topics': {}, 'actions': {}, 'params': {}}
    result.update(sections)
    return result


def full_catalog():
    return catalog(services={'TOOLS': {
        'OPEN_GRIPPER': dict(SERVICE)
    }},
                   topics={'JOINTS': {
                       'JOINT_STATES': dict(TOPIC)
                   }},
                   actions={'ARM': {
                       'ROBOT_ACTION': dict(ACTION)
                   }},
                   params={'SYSTEM': {
                       'HARDWARE_VERSION': dict(PARAM)
                   }})


def full_graph():
    topics = {TOPIC['namespace']: TOPIC['type']}
    topics.update(action_topics(ACTION['namespace'], ACTION['type']))
    return {'services': {SERVICE['namespace']: SERVICE['type']}, 'topics': topics, 'params': [PARAM['namespace']]}


def run(table, graph, hardware_version='ned2', simulation=False):
    return check(table, hardware_version, simulation, graph['services'], graph['topics'], graph['params'])


class TestRosInterfacesChecker(unittest.TestCase):

    def test_matching_catalog_and_graph_has_no_problem(self):
        self.assertEqual([], run(full_catalog(), full_graph()))

    def test_entry_missing_from_the_graph_is_reported_in_each_section(self):
        cases = [
            ('services', lambda g: g['services'].pop(SERVICE['namespace']), SERVICE['namespace']),
            ('topics', lambda g: g['topics'].pop(TOPIC['namespace']), TOPIC['namespace']),
            ('actions', lambda g: g['topics'].pop(ACTION['namespace'] + '/goal'), ACTION['namespace']),
            ('params', lambda g: g['params'].remove(PARAM['namespace']), PARAM['namespace']),
        ]
        for section, remove, namespace in cases:
            graph = full_graph()
            remove(graph)
            problems = run(full_catalog(), graph)
            self.assertTrue(any(p.startswith('missing') and namespace in p for p in problems), (section, problems))

    def test_interface_missing_from_the_catalog_is_reported_in_each_section(self):
        graph = full_graph()
        graph['services']['/niryo_robot/new_service'] = 'niryo_robot_msgs/Trigger'
        graph['topics']['/niryo_robot/new_topic'] = 'std_msgs/Bool'
        graph['topics'].update(action_topics('/niryo_robot/new_action', 'niryo_robot_msgs/NewAction'))
        graph['params'].append('/niryo_robot/new_param')
        problems = run(full_catalog(), graph)
        for namespace in ('/niryo_robot/new_service',
                          '/niryo_robot/new_topic',
                          '/niryo_robot/new_action',
                          '/niryo_robot/new_param'):
            self.assertTrue(any(p.startswith('unlisted') and namespace in p for p in problems), (namespace, problems))
        self.assertEqual(4, len(problems), problems)

    def test_type_mismatch_is_reported_for_services_topics_and_actions(self):
        graph = full_graph()
        graph['services'][SERVICE['namespace']] = 'tools_interface/Other'
        graph['topics'][TOPIC['namespace']] = 'std_msgs/Other'
        graph['topics'].update(action_topics(ACTION['namespace'], 'niryo_robot_arm_commander/OtherAction'))
        problems = run(full_catalog(), graph)
        self.assertEqual(3, len(problems), problems)
        self.assertTrue(all(p.startswith('type mismatch') for p in problems), problems)

    def test_only_conditions_follow_the_robot(self):
        table = full_catalog()
        table['services']['TOOLS']['CHANGE'] = {
            'namespace': '/niryo_robot/tools/change', 'type': 'niryo_robot_msgs/SetInt', 'only': {
                'simulation': True
            }
        }
        table['params']['SYSTEM']['A'] = {
            'namespace': '/a', 'only': [{
                'hardware_version': ['ned3pro']
            }, {
                'simulation': True
            }]
        }
        self.assertEqual([], run(table, full_graph(), 'ned2', False))
        problems = run(table, full_graph(), 'ned3pro', False)
        self.assertEqual(['missing param /a: in the catalog but not on the graph'], problems)
        self.assertEqual(2, len(run(table, full_graph(), 'ned2', True)))

    def test_action_topics_are_not_reported_as_topics(self):
        graph = full_graph()
        graph['topics'].update(action_topics('/niryo_robot/new_action', 'niryo_robot_msgs/NewAction'))
        problems = run(full_catalog(), graph)
        self.assertEqual(
            ['unlisted action /niryo_robot/new_action (niryo_robot_msgs/NewAction): add it to '
             'ros_interfaces.yaml'],
            problems)

    def test_incomplete_action_topics_stay_topics(self):
        live = live_interfaces({}, {'/a/goal': 'x/AGoal', '/a/result': 'x/AResult'}, [])
        self.assertEqual({'/a/goal': 'x/AGoal', '/a/result': 'x/AResult'}, live['topics'])
        self.assertEqual({}, live['actions'])

    def test_volatile_names_aliases_on_demand_and_the_checker_itself_are_ignored(self):
        graph = full_graph()
        graph['params'] += ['/run_id', '/roslaunch/uris/host_localhost__42595']
        graph['services']['/move_group_commander_wrappers_1234_5678/get_loggers'] = 'roscpp/GetLoggers'
        graph['services']['/niryo_robot_database/settings/get'] = 'niryo_robot_database/GetSettings'
        graph['services']['/niryo_robot_database/settings/set'] = 'niryo_robot_database/SetSettings'
        graph['topics']['/niryo_robot_database/setting_update'] = 'niryo_robot_database/Setting'
        graph['services']['/check_ros_interfaces_1234_5678/get_loggers'] = 'roscpp/GetLoggers'
        table = full_catalog()
        table['topics']['VISION'] = {
            'CLIENT_STREAM': {
                'namespace': '/niryo_robot_vision/client_stream', 'type': 'sensor_msgs/CompressedImage'
            }
        }
        self.assertEqual([], run(table, graph))


if __name__ == '__main__':
    unittest.main()
