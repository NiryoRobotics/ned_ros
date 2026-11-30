"""
Compares config/ros_interfaces.yaml with the ROS graph of a running stack, in both directions.
"""
import re
from typing import Any, Dict, Iterable, List, Optional

SECTIONS = ('services', 'topics', 'actions', 'params')
ACTION_TOPICS = ('goal', 'cancel', 'status', 'feedback', 'result')

# Names that change on every boot, and the checker's own anonymous node
VOLATILE = re.compile(r'^(/roslaunch/uris/.*|/run_id|.*/move_group_commander_wrappers_.*|/check_ros_interfaces_.*)$')
# Compatibility aliases registered by niryo_robot_system_api_client, listed under their current names only
ALIASES = {
    '/niryo_robot_database/settings/get',
    '/niryo_robot_database/settings/set',
    '/niryo_robot_database/setting_update',
}
# Registered only when a client uses them
ON_DEMAND = {'/niryo_robot_vision/client_stream'}

# section -> namespace -> type (None for params)
Interfaces = Dict[str, Dict[str, Optional[str]]]


def check(catalog: Dict[str, Any],
          hardware_version: str,
          simulation: bool,
          services: Dict[str, str],
          topics: Dict[str, str],
          params: Iterable[str]) -> List[str]:
    """
    Return one line per difference between the catalog entries that exist on this robot and the graph.
    services and topics map each name to its type; params is the list of param names.
    """
    expected = expected_interfaces(catalog, hardware_version, simulation)
    return compare(expected, live_interfaces(services, topics, params))


def expected_interfaces(catalog: Dict[str, Any], hardware_version: str, simulation: bool) -> Interfaces:
    """
    Catalog entries whose 'only' conditions match the robot.
    """
    expected: Interfaces = {section: {} for section in SECTIONS}
    for section in SECTIONS:
        for entries in (catalog.get(section) or {}).values():
            for entry in entries.values():
                if _is_available(entry.get('only'), hardware_version, simulation):
                    expected[section][entry['namespace']] = entry.get('type')
    return expected


def live_interfaces(services: Dict[str, str], topics: Dict[str, str], params: Iterable[str]) -> Interfaces:
    """
    Graph interfaces without volatile names nor aliases. An action server (its five topics) becomes one action,
    typed after its goal topic without the 'Goal' suffix.
    """
    keep = {name: type_ for name, type_ in topics.items() if not _ignored(name)}
    goals = {name[:-len('/goal')] for name in keep if name.endswith('/goal')}
    actions: Dict[str, Optional[str]] = {}
    for name in sorted(goals):
        if all(f'{name}/{sub}' in keep for sub in ACTION_TOPICS):
            goal_type = keep[f'{name}/goal']
            actions[name] = goal_type[:-len('Goal')] if goal_type.endswith('Goal') else goal_type
            for sub in ACTION_TOPICS:
                del keep[f'{name}/{sub}']
    return {
        'services': {
            name: type_
            for name, type_ in services.items() if not _ignored(name)
        },
        'topics': dict(keep),
        'actions': actions,
        'params': {
            name: None
            for name in params if not _ignored(name)
        },
    }


def compare(expected: Interfaces, live: Interfaces) -> List[str]:
    """
    Missing, unlisted and mistyped interfaces, sorted by section.
    """
    problems = []
    for section in SECTIONS:
        kind = section[:-1]
        exp, got = expected[section], live[section]
        for name in sorted(set(exp) - set(got) - ON_DEMAND):
            problems.append(f'missing {kind} {name}: in the catalog but not on the graph')
        for name in sorted(set(got) - set(exp)):
            type_ = f' ({got[name]})' if got[name] else ''
            problems.append(f'unlisted {kind} {name}{type_}: add it to ros_interfaces.yaml')
        for name in sorted(set(exp) & set(got)):
            if section != 'params' and exp[name] != got[name]:
                problems.append(f'type mismatch {kind} {name}: catalog {exp[name]} != graph {got[name]}')
    return problems


def _ignored(name: str) -> bool:
    return bool(VOLATILE.match(name)) or name in ALIASES


def _is_available(only: Any, hardware_version: str, simulation: bool) -> bool:
    if only is None:
        return True
    conditions = only if isinstance(only, list) else [only]
    return any(_matches(condition, hardware_version, simulation) for condition in conditions)


def _matches(condition: Dict[str, Any], hardware_version: str, simulation: bool) -> bool:
    if 'hardware_version' in condition and hardware_version not in condition['hardware_version']:
        return False
    return 'simulation' not in condition or condition['simulation'] == simulation
