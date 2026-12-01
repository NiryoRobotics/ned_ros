"""
Checks that the entries of config/ros_interfaces.json that exist on a robot are on its ROS graph, with their type.
"""
from typing import Any, Dict, Iterable, List, Optional

SECTIONS = ('services', 'topics', 'actions', 'params')
ACTION_TOPICS = ('goal', 'cancel', 'status', 'feedback', 'result')
# Contract model name of each /niryo_robot/hardware_version
MODEL_OF_HARDWARE_VERSION = {'ned3pro': 'ned3_pro'}

# Registered only when a client uses it, or only by Gazebo
UNCHECKED = {'/niryo_robot_vision/client_stream', '/gazebo_camera/image_raw/compressed'}
# Registered once the system API answers, which does not run with the simulation
UNCHECKED_IN_SIMULATION = {
    '/niryo_robot_reports/run_auto_diagnosis',
    '/niryo_robot_reports/new_day',
    '/niryo_robot_reports/test_report',
}

# section -> name -> type (None for params)
Interfaces = Dict[str, Dict[str, Optional[str]]]


def check(dictionary: Dict[str, Any],
          hardware_version: str,
          simulation: bool,
          services: Dict[str, str],
          topics: Dict[str, str],
          params: Iterable[str]) -> List[str]:
    """
    Return one line per entry expected on this robot that is missing from the graph or has another type.
    services and topics map each name to its type; params is the list of param names.
    """
    live = live_interfaces(services, topics, params)
    problems = []
    for section in SECTIONS:
        kind = section[:-1]
        for key, entry in sorted((dictionary.get(section) or {}).items(), key=lambda item: item[1]['name']):
            name = entry['name']
            if not _is_expected(entry, hardware_version, simulation):
                continue
            present = _param_exists(name, live['params']) if section == 'params' else name in live[section]
            if not present:
                problems.append(f'missing {kind} {name} ({key}): in the dictionary but not on the graph')
            elif section != 'params' and live[section][name] != entry['type']:
                problems.append(f'type mismatch {kind} {name} ({key}): dictionary {entry["type"]} != graph '
                                f'{live[section][name]}')
    return problems


def live_interfaces(services: Dict[str, str], topics: Dict[str, str], params: Iterable[str]) -> Interfaces:
    """
    Graph interfaces. An action server (its five topics) becomes one action, typed after its goal topic without the
    'Goal' suffix.
    """
    keep = dict(topics)
    goals = {name[:-len('/goal')] for name in keep if name.endswith('/goal')}
    actions: Dict[str, Optional[str]] = {}
    for name in sorted(goals):
        if all(f'{name}/{sub}' in keep for sub in ACTION_TOPICS):
            goal_type = keep[f'{name}/goal']
            actions[name] = goal_type[:-len('Goal')] if goal_type.endswith('Goal') else goal_type
            for sub in ACTION_TOPICS:
                del keep[f'{name}/{sub}']
    return {'services': dict(services), 'topics': keep, 'actions': actions, 'params': {name: None for name in params}}


def _is_expected(entry: Dict[str, Any], hardware_version: str, simulation: bool) -> bool:
    name = entry['name']
    if '<' in name or '*' in name or name in UNCHECKED or (simulation and name in UNCHECKED_IN_SIMULATION):
        return False
    model = MODEL_OF_HARDWARE_VERSION.get(hardware_version, hardware_version)
    models_match = 'all' in entry['models'] or model in entry['models']
    return models_match and ('sim' if simulation else 'real') in entry['availability']


def _param_exists(name: str, params: Dict[str, Optional[str]]) -> bool:
    # A dict param is listed by the master as its leaves
    return name in params or any(param.startswith(name + '/') for param in params)
