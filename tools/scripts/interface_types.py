"""ROS types of the interface contract: definition parser, types catalog and types page.

Used by gen_interface_pages.py (catalog niryo_robot_bringup/config/ros_types.json and page
docs/interface_contract/pages/types.md) and by update_external_types.py. Needs nothing but the
standard library, so that it also runs in a bare ROS Noetic environment (Python 3.8).
"""
import json
import math
import re
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

# Kind of an interface -> kind of its type. Below, `kind` is the kind of a type: message, service or action.
TYPE_KIND = {'topic': 'message', 'service': 'service', 'action': 'action'}
EXT_OF_KIND = {'message': 'msg', 'service': 'srv', 'action': 'action'}
# Blocks of a definition, separated by --- lines; a message is one unnamed block.
BLOCKS_OF_KIND = {'message': (None,), 'service': ('request', 'response'), 'action': ('goal', 'result', 'feedback')}
IGNORED_DIRS = ('ros-foxglove-bridge', 'docs', 'build', 'devel', 'install', 'fixtures')
EXTERNAL = 'external'

_INTEGER = 'JSON number (integer)'
_BIG_INTEGER = 'JSON number (integer); not exact above 2^53 in JavaScript'
_FLOAT = 'JSON number; NaN and infinity are sent as null'
_TIME = 'JSON object {"secs": integer, "nsecs": integer}'
_BINARY = ('base64 JSON string in the messages sent by rosbridge, fixed-size arrays included; '
           'in the messages it receives, rosbridge takes a base64 string or an array of numbers')
# ROS primitive -> how rosbridge (rosbridge_library, Noetic) encodes it in JSON.
PRIMITIVES = {
    'bool': 'JSON boolean',
    'int8': _INTEGER, 'uint8': _INTEGER, 'int16': _INTEGER, 'uint16': _INTEGER, 'int32': _INTEGER,
    'uint32': _INTEGER,
    'int64': _BIG_INTEGER, 'uint64': _BIG_INTEGER,
    'float32': _FLOAT, 'float64': _FLOAT,
    'string': 'JSON string',
    'time': _TIME, 'duration': _TIME,
    'char': _INTEGER + '; deprecated alias of uint8',
    'byte': _INTEGER + '; deprecated alias of int8',
    'uint8[]': _BINARY, 'char[]': _BINARY,
}
_FIELD_TYPE = re.compile(r'^([A-Za-z][\w/]*)(\[(\d*)\])?$')
_FLOAT_TYPES = ('float32', 'float64')

Lookup = Callable[[str, str], Optional[Tuple[str, str]]]


class TypeDefinitionError(Exception):
    pass


# --- Scope ---------------------------------------------------------------------------------------
def in_catalog(entry: dict) -> bool:
    """A topic, service or action is in the catalog unless it has a `schema` or a wildcard type."""
    return entry['kind'] in TYPE_KIND and not entry.get('schema') and '*' not in entry['type']


def catalog_key(entry: dict) -> str:
    """Key of the type in the catalog: the `type` of the dictionary (<package>/<Name>Action for an action)."""
    return _catalog_key(entry['type'], TYPE_KIND[entry['kind']])


def _catalog_key(type_name: str, kind: str) -> str:
    return type_name + 'Action' if kind == 'action' else type_name


def _roots(components: List[dict], section: str) -> List[Tuple[str, str, str]]:
    """(type, kind of the type, "<file>: <ROS name>") of the entries of a section that follow the catalog rule.

    Entries that are not well formed are skipped: gen_interface_pages.py reports them.
    """
    roots = []
    for component in components:
        entries = component.get(section)
        for entry in entries if isinstance(entries, list) else []:
            if (isinstance(entry, dict) and isinstance(entry.get('type'), str) and entry.get('kind') in TYPE_KIND
                    and in_catalog(entry)):
                roots.append((entry['type'], TYPE_KIND[entry['kind']],
                              '{}: {}'.format(component.get('_file'), entry.get('name'))))
    return roots


def catalog_roots(components: List[dict]) -> List[Tuple[str, str, str]]:
    """Types of the `provides`: the roots of the catalog."""
    return _roots(components, 'provides')


def uses_roots(components: List[dict]) -> List[Tuple[str, str, str]]:
    """Types of the `uses`: they must have a definition, but are not in the catalog."""
    return _roots(components, 'uses')


# --- Definition files ----------------------------------------------------------------------------
class TypeResolver:
    """Find the definition of a ROS type in the workspace, then in the external types."""

    def __init__(self, workspace: Path, external: Dict[str, str]):
        self.workspace = Path(workspace)
        self.external = external
        self.index = {}  # type: Dict[Tuple[str, str], Path]
        for ext in EXT_OF_KIND.values():
            for path in sorted(self.workspace.rglob('*.' + ext)):
                parts = path.relative_to(self.workspace).parts
                # Hidden directories (.git, worktrees under .claude...) hold copies of the interface files.
                if any(part in IGNORED_DIRS or part.startswith('.') for part in parts):
                    continue
                if path.parent.name != ext:
                    continue
                self.index[(path.parent.parent.name + '/' + path.stem, ext)] = path

    def lookup(self, type_name: str, kind: str) -> Optional[Tuple[str, str]]:
        """Return (source, definition text) of a message, service or action type, None when unknown."""
        path = self.index.get((type_name, EXT_OF_KIND[kind]))
        if path is not None:
            return path.relative_to(self.workspace).as_posix(), path.read_text(encoding='utf-8')
        if type_name in self.external:
            return EXTERNAL, self.external[type_name]
        return None


# --- Parser --------------------------------------------------------------------------------------
def _constant_value(type_name: str, text: str):
    if type_name == 'bool':
        if text.lower() not in ('true', 'false', '1', '0'):
            raise ValueError(text)
        return text.lower() in ('true', '1')
    if type_name in _FLOAT_TYPES:
        value = float(text)
        if math.isnan(value) or math.isinf(value):  # no JSON form
            raise ValueError(text)
        return value
    return int(text)  # decimal only, as genmsg: 010 is 10 and 0x10 is refused


def _parse_line(line: str, package: str) -> Optional[Tuple[str, dict]]:
    """Return ('fields' | 'constants', item) for a field or constant line, None for a blank or comment line."""
    code, _, comment = line.partition('#')
    code = code.strip()
    if not code:
        return None
    declaration, is_constant, value = code.partition('=')
    words = declaration.split()
    match = _FIELD_TYPE.match(words[0]) if len(words) == 2 else None
    if not match or (is_constant and match.group(2)):
        raise TypeDefinitionError('cannot read the line "{}"'.format(line.strip()))
    type_name, name = match.group(1), words[1]
    if is_constant:
        item = {'name': name, 'type': type_name}
        if type_name == 'string':
            # No comment on a string constant: everything after the = is its value.
            item['value'] = line.partition('=')[2].strip()
            return 'constants', item
        try:
            item['value'] = _constant_value(type_name, value.strip())
        except ValueError:
            raise TypeDefinitionError('constant {}: "{}" is not a {} value'.format(name, value.strip(), type_name))
    else:
        if type_name == 'Header':
            type_name = 'std_msgs/Header'
        elif type_name not in PRIMITIVES and '/' not in type_name:
            type_name = package + '/' + type_name
        item = {'name': name, 'type': type_name}
        if match.group(2):
            item['array'] = True
            if match.group(3):
                item['length'] = int(match.group(3))
    doc = comment.strip('# \t')
    if doc:
        item['doc'] = doc
    return ('constants' if is_constant else 'fields'), item


def _parse_block(lines: List[str], package: str) -> dict:
    block = {'fields': [], 'constants': []}  # type: Dict[str, List[dict]]
    for line in lines:
        parsed = _parse_line(line, package)
        if parsed:
            block[parsed[0]].append(parsed[1])
    if not block['constants']:
        del block['constants']
    return block


def parse_definition(text: str, kind: str, package: str) -> dict:
    """Parse the text of a .msg / .srv / .action file (kind: message, service or action).

    A message gives {fields, constants}; a service {request, response} and an action {goal, result,
    feedback}, each with its own fields and constants. `constants` is left out when there is none.
    `doc` is the comment written on the line of the field or constant, never the comment lines above it.
    """
    blocks = [[]]  # type: List[List[str]]
    for line in text.splitlines():
        if line.partition('#')[0].strip() == '---':
            blocks.append([])
        else:
            blocks[-1].append(line)
    names = BLOCKS_OF_KIND[kind]
    if len(blocks) != len(names):
        raise TypeDefinitionError('a {} has {} block(s), {} found'.format(kind, len(names), len(blocks)))
    if kind == 'message':
        return _parse_block(blocks[0], package)
    return {name: _parse_block(block, package) for name, block in zip(names, blocks)}


def _blocks(definition: dict) -> List[Tuple[Optional[str], dict]]:
    """Blocks of a parsed definition or catalog type: [(None, message)] or [(request, ...), (response, ...)]."""
    if 'fields' in definition:
        return [(None, definition)]
    names = BLOCKS_OF_KIND['service'] if 'request' in definition else BLOCKS_OF_KIND['action']
    return [(name, definition[name]) for name in names]


def referenced_types(definition: dict) -> List[str]:
    """Message types of the fields, in first-seen order."""
    found = []  # type: List[str]
    for _, block in _blocks(definition):
        for field in block['fields']:
            if field['type'] not in PRIMITIVES and field['type'] not in found:
                found.append(field['type'])
    return found


# --- Catalog -------------------------------------------------------------------------------------
def _missing_error(missing: Dict[str, List[str]]) -> TypeDefinitionError:
    return TypeDefinitionError('\n'.join('{}: definition not found (referenced by {})'.format(
        name, ', '.join(referrers)) for name, referrers in sorted(missing.items())))


def check_definitions(roots: List[Tuple[str, str, str]], lookup: Lookup) -> None:
    """Raise TypeDefinitionError when a root type has no definition. The types it nests are not looked at."""
    missing = {}  # type: Dict[str, List[str]]
    for type_name, kind, referrer in roots:
        if lookup(type_name, kind) is None and referrer not in missing.setdefault(type_name, []):
            missing[type_name].append(referrer)
    if missing:
        raise _missing_error(missing)


def build_catalog(roots: List[Tuple[str, str, str]], lookup: Lookup) -> Tuple[Dict[str, dict], Dict[str, str]]:
    """Catalog of the root types and of every message type they reference, recursively, sorted by key.

    A root is (type as written in the contract, kind of the type, who references it); lookup
    returns (source, definition text) or None. Returns the catalog and the definition text of each
    of its types. Raises TypeDefinitionError when a definition is missing or cannot be read, or when
    one key is asked with two kinds (a message and a service of the same name, a field whose type is
    named as an action key).
    """
    types = {}  # type: Dict[str, dict]
    texts = {}  # type: Dict[str, str]
    first_referrer = {}  # type: Dict[str, str]
    missing = {}  # type: Dict[str, List[str]]
    todo = list(reversed(roots))
    while todo:
        type_name, kind, referrer = todo.pop()
        key = _catalog_key(type_name, kind)
        if key in types:
            if types[key]['kind'] != kind:
                raise TypeDefinitionError('{}: {} for {} and {} for {}, the catalog has one entry per name'
                                          .format(key, types[key]['kind'], first_referrer[key], kind, referrer))
            continue
        if key in missing:
            if referrer not in missing[key]:
                missing[key].append(referrer)
            continue
        found = lookup(type_name, kind)
        if found is None:
            missing[key] = [referrer]
            continue
        try:
            definition = parse_definition(found[1], kind, type_name.split('/')[0])
        except TypeDefinitionError as exc:
            raise TypeDefinitionError('{}: {}'.format(key, exc))
        types[key] = dict({'kind': kind, 'source': found[0]}, **definition)
        texts[key] = found[1]
        first_referrer[key] = referrer
        todo += [(nested, 'message', key) for nested in reversed(referenced_types(definition))]
    if missing:
        raise _missing_error(missing)
    return {key: types[key] for key in sorted(types)}, texts


def render_catalog(types: Dict[str, dict]) -> str:
    """JSON of the catalog: the primitives and their JSON encoding, then the types."""
    return json.dumps({'primitives': PRIMITIVES, 'types': types}, indent=2, ensure_ascii=False,
                      allow_nan=False) + '\n'


# --- Types page ----------------------------------------------------------------------------------
def md_cell(text: str) -> str:
    return text.replace('|', '\\|').replace('\n', '<br>')


def md_details(summary: str, text: str) -> List[str]:
    """Collapsed block showing the text as it is."""
    return ['<details><summary>{}</summary>'.format(summary), '', '```', text.strip('\n'), '```', '</details>', '']


def type_anchor(type_name: str) -> str:
    """Anchor Markdown renderers (GitLab, GitHub) build from a heading made of the type name."""
    return re.sub(r'[^\w-]', '', type_name.lower())


def _type_link(type_name: str, suffix: str = '') -> str:
    return '[`{}{}`](#{})'.format(type_name, suffix, type_anchor(type_name))


def _block_lines(block: dict) -> List[str]:
    lines = []  # type: List[str]
    if block['fields']:
        lines += ['| Field | Type | Description |', '|---|---|---|']
        for field in block['fields']:
            suffix = '[{}]'.format(field.get('length', '')) if field.get('array') else ''
            shown = ('`{}{}`'.format(field['type'], suffix) if field['type'] in PRIMITIVES
                     else _type_link(field['type'], suffix))
            lines.append('| `{}` | {} | {} |'.format(field['name'], shown, md_cell(field.get('doc', ''))))
    else:
        lines.append('No field.')
    if block.get('constants'):
        lines += ['', '| Constant | Type | Value | Description |', '|---|---|---|---|']
        lines += ['| `{}` | `{}` | `{}` | {} |'.format(
            c['name'], c['type'], md_cell(json.dumps(c['value'], ensure_ascii=False)), md_cell(c.get('doc', '')))
            for c in block['constants']]
    return lines + ['']


def render_types_page(types: Dict[str, dict], interfaces: Dict[str, List[Tuple[str, str]]],
                      texts: Dict[str, str]) -> str:
    """Markdown page of the catalog.

    interfaces: type -> [(key of an interface of that type, link to its entry)]; texts: type -> text of
    its definition file, shown collapsed under the tables (the comments above the fields are read there).
    """
    anchors = {}  # type: Dict[str, str]
    for name in types:
        other = anchors.setdefault(type_anchor(name), name)
        if other != name:
            raise TypeDefinitionError('{} and {}: same anchor in the types page'.format(other, name))
    referrers = {}  # type: Dict[str, List[str]]
    for name, definition in types.items():
        for nested in referenced_types(definition):
            referrers.setdefault(nested, []).append(name)

    lines = [
        '# ROS types', '',
        'Fields of the types of the provided topics, services and actions, and of the types they nest. '
        'Machine-readable form: `niryo_robot_bringup/config/ros_types.json`. Rules: see the [README](../README.md).',
        '', '_Generated from the `.msg` / `.srv` / `.action` files and `external_types.yaml` — do not edit._', '',
        'An action type (`<package>/<Name>Action`) is described by its goal, its result and its feedback: what '
        'an action client (roslibjs `ActionClient`) sends and receives. On the raw actionlib topics they are '
        'wrapped in `<Name>ActionGoal` {`header`, `goal_id`, `goal`}, `<Name>ActionResult` {`header`, `status`, '
        '`result`} and `<Name>ActionFeedback` {`header`, `status`, `feedback`}, which are not on this page.', '',
        '## Primitives', '',
        'JSON encoding by rosbridge, with its default settings. The base64 form of `uint8[]` and `char[]` is the '
        'one of a field whose type is `uint8` or `char` and that is an array (`"array": true` in the catalog).', '',
        '| Primitive | JSON encoding (rosbridge) |', '|---|---|',
    ]
    lines += ['| `{}` | {} |'.format(name, md_cell(text)) for name, text in PRIMITIVES.items()]
    lines += ['', '## Types', '']
    for name, definition in types.items():
        source = EXTERNAL if definition['source'] == EXTERNAL else 'source `{}`'.format(definition['source'])
        lines += ['### ' + name, '', '{} · {}'.format(definition['kind'].capitalize(), source)]
        used_by = ['[`{}`]({})'.format(key, link) for key, link in interfaces.get(name, [])]
        used_by += [_type_link(referrer) for referrer in referrers.get(name, [])]
        if used_by:
            lines[-1] += '  '
            lines.append('Used by: ' + ', '.join(used_by))
        lines.append('')
        for block_name, block in _blocks(definition):
            if block_name:
                lines += ['**{}**'.format(block_name.capitalize()), '']
            lines += _block_lines(block)
        text = '\n'.join(line.rstrip() for line in texts.get(name, '').splitlines()).strip('\n')
        if text:
            lines += md_details('Raw definition', text)
    return '\n'.join(lines).rstrip('\n') + '\n'
