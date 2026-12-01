#!/usr/bin/env python3
import unittest

from niryo_robot_bringup.ros_interfaces_checker import check

SERVICE = {'name': '/niryo_robot/tools/open_gripper', 'type': 'tools_interface/ToolCommand'}
TOPIC = {'name': '/joint_states', 'type': 'sensor_msgs/JointState'}
ACTION = {'name': '/niryo_robot_arm_commander/robot_action', 'type': 'niryo_robot_arm_commander/RobotMoveAction'}
PARAM = {'name': '/niryo_robot/hardware_version', 'type': 'string'}
EVERYWHERE = {'models': ['all'], 'availability': ['real', 'sim']}


def entry(base, **changes):
    result = dict(base, **EVERYWHERE)
    result.update(changes)
    return result


def action_topics(name, action_type):
    return {
        f'{name}/goal': f'{action_type}Goal',
        f'{name}/cancel': 'actionlib_msgs/GoalID',
        f'{name}/status': 'actionlib_msgs/GoalStatusArray',
        f'{name}/feedback': f'{action_type}Feedback',
        f'{name}/result': f'{action_type}Result',
    }


def full_dictionary():
    return {
        'services': {
            'openGripper': entry(SERVICE)
        },
        'topics': {
            'jointStatesStream': entry(TOPIC)
        },
        'actions': {
            'moveArm': entry(ACTION)
        },
        'params': {
            'hardwareVersionParam': entry(PARAM)
        },
    }


def full_graph():
    topics = {TOPIC['name']: TOPIC['type']}
    topics.update(action_topics(ACTION['name'], ACTION['type']))
    return {'services': {SERVICE['name']: SERVICE['type']}, 'topics': topics, 'params': [PARAM['name']]}


def run(dictionary, graph, hardware_version='ned2', simulation=False):
    return check(dictionary, hardware_version, simulation, graph['services'], graph['topics'], graph['params'])


class TestRosInterfacesChecker(unittest.TestCase):

    def test_matching_dictionary_and_graph_has_no_problem(self):
        self.assertEqual([], run(full_dictionary(), full_graph()))

    def test_entry_missing_from_the_graph_is_reported_in_each_section(self):
        cases = [
            ('services', lambda g: g['services'].pop(SERVICE['name']), SERVICE['name']),
            ('topics', lambda g: g['topics'].pop(TOPIC['name']), TOPIC['name']),
            ('actions', lambda g: g['topics'].pop(ACTION['name'] + '/goal'), ACTION['name']),
            ('params', lambda g: g['params'].remove(PARAM['name']), PARAM['name']),
        ]
        for section, remove, name in cases:
            graph = full_graph()
            remove(graph)
            problems = run(full_dictionary(), graph)
            self.assertEqual(1, len(problems), (section, problems))
            self.assertTrue(problems[0].startswith('missing') and name in problems[0], (section, problems))

    def test_interfaces_of_the_graph_without_entry_are_not_reported(self):
        graph = full_graph()
        graph['services']['/niryo_robot/new_service'] = 'niryo_robot_msgs/Trigger'
        graph['topics']['/niryo_robot/new_topic'] = 'std_msgs/Bool'
        graph['topics'].update(action_topics('/niryo_robot/new_action', 'niryo_robot_msgs/NewAction'))
        graph['params'].append('/niryo_robot/new_param')
        self.assertEqual([], run(full_dictionary(), graph))

    def test_type_mismatch_is_reported_for_services_topics_and_actions(self):
        graph = full_graph()
        graph['services'][SERVICE['name']] = 'tools_interface/Other'
        graph['topics'][TOPIC['name']] = 'std_msgs/Other'
        graph['topics'].update(action_topics(ACTION['name'], 'niryo_robot_arm_commander/OtherAction'))
        problems = run(full_dictionary(), graph)
        self.assertEqual(3, len(problems), problems)
        self.assertTrue(all(p.startswith('type mismatch') for p in problems), problems)

    def test_models_and_availability_follow_the_robot(self):
        dictionary = full_dictionary()
        dictionary['services']['changeTool'] = entry({'name': '/a', 'type': 'x/A'}, availability=['sim'])
        dictionary['services']['scanBus'] = entry({'name': '/b', 'type': 'x/B'}, models=['ned3_pro'])
        dictionary['services']['calibrateOne'] = entry({'name': '/c', 'type': 'x/C'}, models=['niryo_one', 'ned'])
        self.assertEqual([], run(dictionary, full_graph(), 'ned2', False))
        self.assertEqual(['missing service /a (changeTool): in the dictionary but not on the graph'],
                         run(dictionary, full_graph(), 'ned2', True))
        self.assertEqual(['missing service /b (scanBus): in the dictionary but not on the graph'],
                         run(dictionary, full_graph(), 'ned3pro', False))

    def test_names_with_a_placeholder_are_not_checked(self):
        dictionary = full_dictionary()
        dictionary['services']['callRosapi'] = entry({'name': '/rosapi/*', 'type': 'rosapi/*'})
        dictionary['params']['stepperParam'] = entry({'name': '/steppers/stepper_<n>', 'type': 'dict'})
        self.assertEqual([], run(dictionary, full_graph()))

    def test_dict_param_exists_through_its_leaves(self):
        dictionary = full_dictionary()
        dictionary['params']['stateCodesParam'] = entry({'name': '/tools/state_dict', 'type': 'dict'})
        graph = full_graph()
        graph['params'] += ['/tools/state_dict/ping_ok', '/tools/state_dict/timeout']
        self.assertEqual([], run(dictionary, graph))
        graph['params'] = [PARAM['name'], '/tools/state_dict_other']
        self.assertEqual(1, len(run(dictionary, graph)))

    def test_interfaces_registered_on_demand_or_by_absent_programs_are_not_checked(self):
        dictionary = full_dictionary()
        dictionary['topics']['clientVideoStream'] = entry({
            'name': '/niryo_robot_vision/client_stream', 'type': 'sensor_msgs/CompressedImage'
        })
        dictionary['topics']['gazeboCameraStream'] = entry(
            {
                'name': '/gazebo_camera/image_raw/compressed', 'type': 'sensor_msgs/CompressedImage'
            },
            availability=['sim'])
        dictionary['services']['runAutoDiagnosis'] = entry({
            'name': '/niryo_robot_reports/run_auto_diagnosis', 'type': 'niryo_robot_reports/RunAutoDiagnosis'
        })
        self.assertEqual([], run(dictionary, full_graph(), 'ned2', True))
        # On the real robot the system API runs, so the reports interfaces are expected
        self.assertEqual([
            'missing service /niryo_robot_reports/run_auto_diagnosis (runAutoDiagnosis): in the dictionary but not '
            'on the graph'
        ],
                         run(dictionary, full_graph(), 'ned2', False))


if __name__ == '__main__':
    unittest.main()
