#!/usr/bin/env python3
"""Generate the interface pages from the YAML interface contract.

Reads docs/interface_contract/components/*.yaml, checks them against
contract.schema.json and the cross-file rules, then renders one Markdown page
per component plus an index into docs/interface_contract/pages/, and the dictionary of the
provided interfaces read by the robot API (niryo_robot_bringup/config/ros_interfaces.json).
With --check nothing is written: the script fails when the pages or the dictionary are not up to date.
"""
import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml
from jsonschema import Draft7Validator
from jsonschema.exceptions import SchemaError

ROOT = Path(__file__).resolve().parents[2]
CONTRACT_DIR = ROOT / 'docs' / 'interface_contract'
DICTIONARY_PATH = ROOT / 'niryo_robot_bringup' / 'config' / 'ros_interfaces.json'

EXT_OF_KIND = {'topic': 'msg', 'service': 'srv', 'action': 'action'}
SECTION_OF_KIND = {'topic': 'topics', 'service': 'services', 'action': 'actions', 'parameter': 'params'}
IGNORED_DIRS = ('ros-foxglove-bridge', 'docs', 'build', 'devel', 'install', 'fixtures')
LEGEND = [
    ('kind', 'topic, service, action, parameter'),
    ('role', 'publish, subscribe, server, client, read, read_write'),
    ('models', 'all, niryo_one, ned, ned2, ned3_pro'),
    ('audience', 'clients, system_software, modbus, internal, debug, simulation, deprecated_models'),
    ('availability', 'real, sim'),
    ('status', 'active, obsolete'),
]
# Nature of the interface, said by the end of its key (see "Choosing a key" in the README).
TOPIC_SUFFIXES = ('Status', 'Event', 'List', 'Stream', 'Command')
# A topic the stack subscribes to: a command written by a client, a flow or a state.
SUBSCRIBED_TOPIC_SUFFIXES = ('Command', 'Stream', 'Status')
PARAM_SUFFIX = 'Param'
BANNED_SUFFIX = 'State'
# A description (component or entry) is short; the longer facts of an entry go to its `details`.
MAX_DESCRIPTION_WORDS = 40


class ContractError(Exception):
    pass


def load_components(components_dir: Path) -> List[dict]:
    """Load every *.yaml of the directory, sorted by file name."""
    components = []
    for path in sorted(Path(components_dir).glob('*.yaml'), key=lambda p: p.name):
        try:
            data = yaml.safe_load(path.read_text(encoding='utf-8'))
        except yaml.YAMLError as exc:
            raise ContractError('{}: invalid YAML: {}'.format(path.name, exc))
        if not isinstance(data, dict):
            raise ContractError('{}: the top level must be a mapping'.format(path.name))
        data['_file'] = path.name
        data['_slug'] = path.stem
        components.append(data)
    return components


def key_nature_error(key: object, kind: object, role: object) -> Optional[str]:
    """Return why the key does not say the nature of the interface, None when it does."""
    if not isinstance(key, str):
        return None
    if key.endswith(BANNED_SUFFIX):
        return 'the suffix {} is not allowed, a state topic ends with Status'.format(BANNED_SUFFIX)
    if kind == 'topic':
        if role == 'subscribe' and not key.endswith(SUBSCRIBED_TOPIC_SUFFIXES):
            return 'a subscribed topic key must end with one of {}'.format(', '.join(SUBSCRIBED_TOPIC_SUFFIXES))
        if not key.endswith(TOPIC_SUFFIXES):
            return 'a topic key must end with one of {}'.format(', '.join(TOPIC_SUFFIXES))
    elif kind == 'parameter':
        if not key.endswith(PARAM_SUFFIX):
            return 'a parameter key must end with {}'.format(PARAM_SUFFIX)
    elif kind in ('service', 'action'):
        forbidden = TOPIC_SUFFIXES + (PARAM_SUFFIX,)
        if key.endswith(forbidden):
            return 'a {} key is a verb phrase and must not end with one of {} (topic and parameter suffixes)'.format(
                kind, ', '.join(forbidden))
    return None


def validate(components: List[dict], schema: dict) -> List[str]:
    """Return the list of "<file>: <message>" errors, empty when valid."""
    errors = []  # type: List[str]
    validator = Draft7Validator(schema)
    for comp in components:
        data = {k: v for k, v in comp.items() if k not in ('_file', '_slug')}
        for err in sorted(validator.iter_errors(data), key=lambda e: [str(p) for p in e.absolute_path]):
            path = '/'.join(str(p) for p in err.absolute_path)
            errors.append('{}: {}{}'.format(comp['_file'], path + ': ' if path else '', err.message))

    for comp in components:
        for entry in comp.get('provides') or []:
            if isinstance(entry, dict):
                problem = key_nature_error(entry.get('key'), entry.get('kind'), entry.get('role'))
                if problem:
                    errors.append('{}: key "{}": {}'.format(comp['_file'], entry.get('key'), problem))

    for comp in components:
        if isinstance(comp.get('description'), str):
            words = len(comp['description'].split())
            if words > MAX_DESCRIPTION_WORDS:
                errors.append('{}: component description of {} words, {} at most'.format(
                    comp['_file'], words, MAX_DESCRIPTION_WORDS))
        for section in ('provides', 'uses'):
            for entry in comp.get(section) or []:
                if not isinstance(entry, dict) or not isinstance(entry.get('description'), str):
                    continue
                words = len(entry['description'].split())
                if words > MAX_DESCRIPTION_WORDS:
                    errors.append('{}: {}: description of {} words, {} at most (move the rest to details)'.format(
                        comp['_file'], entry.get('name'), words, MAX_DESCRIPTION_WORDS))

    keys = {}  # type: Dict[str, str]
    names = {}  # type: Dict[Tuple[str, str], str]
    for comp in components:
        for entry in comp.get('provides') or []:
            if not isinstance(entry, dict):
                continue
            key = entry.get('key')
            if isinstance(key, str):
                # Case-insensitive: the page anchors are the lower-cased keys.
                if key.lower() in keys:
                    errors.append('{}: key "{}" already declared in {}'.format(comp['_file'], key,
                                                                              keys[key.lower()]))
                else:
                    keys[key.lower()] = comp['_file']
            # A ROS name is provided once per kind (a topic and a service may share a name).
            name, kind = entry.get('name'), entry.get('kind')
            if isinstance(name, str) and isinstance(kind, str):
                if (name, kind) in names:
                    errors.append('{}: name "{}" ({}) already declared in {}'.format(
                        comp['_file'], name, kind, names[(name, kind)]))
                else:
                    names[(name, kind)] = comp['_file']
    return errors


# --- Type resolution -----------------------------------------------------------------------------
class TypeResolver:
    """Find the definition of a ROS type in the workspace, then in the external types."""

    def __init__(self, workspace: Path, external: Dict[str, str]):
        self.external = external
        self.index = {}  # type: Dict[Tuple[str, str], Path]
        workspace = Path(workspace)
        for ext in ('msg', 'srv', 'action'):
            for path in sorted(workspace.rglob('*.' + ext)):
                parts = path.relative_to(workspace).parts
                # Hidden directories (.git, worktrees under .claude...) hold copies of the interface files.
                if any(part in IGNORED_DIRS or part.startswith('.') for part in parts):
                    continue
                if path.parent.name != ext:
                    continue
                self.index[(path.parent.parent.name + '/' + path.stem, ext)] = path

    def _find(self, type_name: str, kind: str) -> Optional[Path]:
        ext = EXT_OF_KIND.get(kind)
        if ext is None:
            return None
        for candidate in (ext, 'msg', 'srv', 'action'):
            if (type_name, candidate) in self.index:
                return self.index[(type_name, candidate)]
        return None

    def definition(self, type_name: str, kind: str) -> Optional[str]:
        if kind not in EXT_OF_KIND:
            return None
        path = self._find(type_name, kind)
        if path is not None:
            return self._read(path)
        return self.external.get(type_name)

    @staticmethod
    def _read(path: Path) -> str:
        lines = path.read_text(encoding='utf-8').splitlines()
        while lines and (not lines[0].strip() or re.match(r'#\s*(Copyright|See LICENSE)', lines[0])):
            lines.pop(0)
        out = []  # type: List[str]
        for line in lines:  # collapse runs of blank lines
            if line.strip() or (out and out[-1].strip()):
                out.append(line.rstrip())
        return '\n'.join(out).strip()

    def nested(self, type_name: str, kind: str) -> List[str]:
        """Workspace message types referenced, recursively, in first-seen order."""
        found = []  # type: List[str]
        self._collect(type_name, kind, found)
        return found

    def _collect(self, type_name: str, kind: str, found: List[str]) -> None:
        path = self._find(type_name, kind)
        if path is None:
            return
        package = type_name.split('/')[0]
        for line in path.read_text(encoding='utf-8').splitlines():
            line = line.split('#')[0].strip()
            if not line or line == '---' or '=' in line:
                continue
            field_type = re.sub(r'\[.*\]$', '', line.split()[0])
            candidate = field_type if '/' in field_type else package + '/' + field_type
            if (candidate, 'msg') in self.index and candidate not in found:
                found.append(candidate)
                self._collect(candidate, 'topic', found)


# --- Rendering -----------------------------------------------------------------------------------
def _anchor(key: str) -> str:
    # Markdown renderers (GitLab, GitHub) lower-case the heading to build its anchor.
    return key.lower()


def _cell(text: str) -> str:
    return text.replace('|', '\\|').replace('\n', '<br>')


def _node(text: str) -> str:
    """Node field on one Markdown line: one code span per line, joined by <br>."""
    return '<br>'.join('`{}`'.format(_cell(line.strip())) for line in text.splitlines() if line.strip())


def _code_block(text: str) -> List[str]:
    return ['```', text.strip('\n'), '```']


def _details(summary: str, text: str) -> List[str]:
    return ['<details><summary>{}</summary>'.format(summary), ''] + _code_block(text) + ['</details>', '']


def _needs_definition(entry: dict) -> bool:
    type_name = entry['type']
    return (entry['kind'] in EXT_OF_KIND and not entry.get('schema')
            and '/' in type_name and '*' not in type_name)


def _entry_lines(entry: dict, resolver: TypeResolver) -> List[str]:
    lines = ['### ' + entry['key'], '']
    if entry['tags']:
        lines += [' '.join('`#{}`'.format(t) for t in entry['tags']), '']
    head = '**{}** ({}{}) · `{}`'.format(entry['kind'].capitalize(), entry['role'],
                                        ', ' + entry['rate'] if entry.get('rate') else '', entry['name'])
    lines += [head + '  ']
    extras = []
    if 'latched' in entry:
        extras.append('latched: {}'.format('yes' if entry['latched'] else 'no'))
    if 'queue_size' in entry:
        extras.append('queue size: {}'.format(entry['queue_size']))
    if entry.get('qos_note'):
        extras.append(entry['qos_note'])
    if extras:
        lines += [' · '.join(extras) + '  ']
    lines += ['Type: `{}` · audience: {}'.format(entry['type'] or '-', ', '.join(entry['audience']) or '-')]
    badges = []
    if entry.get('to_confirm'):
        badges.append('⚠ to confirm: ' + ', '.join(entry['to_confirm']))
    if entry.get('deprecated'):
        badges.append('⛔ deprecated: ' + entry['deprecated'])
    if badges:
        lines += ['', ' · '.join(badges)]
    lines += ['', entry['description'], '']
    if entry.get('details'):
        lines += ['<details><summary>Details</summary>', '', entry['details'], '', '</details>', '']
    if entry.get('example'):
        lines += ['Example:', ''] + _code_block(entry['example']) + ['']
    if entry.get('schema'):
        lines += _details('Schema', entry['schema'])
    else:
        definition = resolver.definition(entry['type'], entry['kind'])
        if definition is not None:
            lines += _details('Definition (from the interface file)', definition)
            for nested in resolver.nested(entry['type'], entry['kind']):
                nested_def = resolver.definition(nested, 'topic')
                if nested_def is not None:
                    lines += _details('Nested type <code>{}</code>'.format(nested), nested_def)
        elif _needs_definition(entry):
            lines += ['_Type `{}`: definition not found._'.format(entry['type']), '']
    return lines


def render_component(component: dict, resolver: TypeResolver) -> str:
    provides = component.get('provides') or []
    uses = component.get('uses') or []
    lines = [
        '# ' + component['component'], '',
        'Node {} · status **{}**'.format(_node(component['node']), component['status']),
        '', component['description'], '',
        '_Generated from `components/{}.yaml` — do not edit._'.format(component['_slug']), '',
        '## Provided interfaces', '',
    ]
    if provides:
        lines += ['| Key | Kind | Name | Models | Real / Sim |', '|---|---|---|---|---|']
        for e in provides:
            lines.append('| [`{}`](#{}) | {} | `{}` | {} | {} / {} |'.format(
                e['key'], _anchor(e['key']), e['kind'], _cell(e['name']), ', '.join(e['models']),
                '✓' if 'real' in e['availability'] else '✗', '✓' if 'sim' in e['availability'] else '✗'))
        lines.append('')
        for e in provides:
            lines += _entry_lines(e, resolver)
    else:
        lines += ['None.', '']
    lines += ['## Dependencies', '']
    if uses:
        lines += ['| Name | Kind | Role | Type | Audience |', '|---|---|---|---|---|']
        for e in uses:
            lines.append('| `{}` | {} | {} | `{}` | {} |'.format(
                _cell(e['name']), e['kind'], e['role'], e['type'], ', '.join(e['audience'])))
        lines.append('')
    else:
        lines += ['None.', '']
    return '\n'.join(lines).rstrip('\n') + '\n'


def render_index(components: List[dict]) -> str:
    lines = [
        '# Interface contract', '',
        'Generated from `components/*.yaml` — do not edit. Rules: see the [README](../README.md).', '',
        '| Component | Node | Provides | Uses |', '|---|---|---|---|',
    ]
    for c in components:
        lines.append('| [{}]({}.md) | {} | {} | {} |'.format(
            c['component'], c['_slug'], _node(c['node']), len(c.get('provides') or []), len(c.get('uses') or [])))
    lines += ['', '## Legend', '', '| Field | Values |', '|---|---|']
    lines += ['| {} | {} |'.format(k, v) for k, v in LEGEND]
    return '\n'.join(lines) + '\n'


def render_dictionary(components: List[dict]) -> str:
    """JSON of the provided interfaces, by section then key: ROS name, type, models and availability."""
    sections = {section: {} for section in SECTION_OF_KIND.values()}  # type: Dict[str, Dict[str, dict]]
    for comp in components:
        for entry in comp.get('provides') or []:
            item = {
                'name': entry['name'],
                # Action clients (roslib) take the <package>/<Name>Action type
                'type': entry['type'] + 'Action' if entry['kind'] == 'action' else entry['type'],
                'models': entry['models'],
                'availability': entry['availability'],
            }
            if entry.get('deprecated'):
                item['deprecated'] = entry['deprecated']
            sections[SECTION_OF_KIND[entry['kind']]][entry['key']] = item
    return json.dumps(sections, indent=2, sort_keys=True) + '\n'


# --- Generation and CLI --------------------------------------------------------------------------
def _warnings(components: List[dict], resolver: TypeResolver) -> List[str]:
    out = []
    for comp in components:
        for entry in (comp.get('provides') or []) + (comp.get('uses') or []):
            if _needs_definition(entry) and resolver.definition(entry['type'], entry['kind']) is None:
                out.append('WARNING: {}: {}: definition of {} not found'.format(
                    comp['_file'], entry['name'], entry['type']))
    return out


def _load_external(contract_dir: Path) -> Dict[str, str]:
    path = contract_dir / 'external_types.yaml'
    if not path.exists():
        return {}
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ContractError('{}: invalid YAML: {}'.format(path.name, exc))
    if data is None:
        return {}
    if not isinstance(data, dict) or not all(isinstance(k, str) and isinstance(v, str) for k, v in data.items()):
        raise ContractError('{}: must be a mapping of type name to definition text'.format(path.name))
    return data


def _load_schema(contract_dir: Path) -> dict:
    path = contract_dir / 'contract.schema.json'
    try:
        schema = json.loads(path.read_text(encoding='utf-8'))
    except OSError as exc:
        raise ContractError('{}: cannot be read: {}'.format(path.name, exc.strerror or exc))
    except ValueError as exc:
        raise ContractError('{}: invalid JSON: {}'.format(path.name, exc))
    try:
        Draft7Validator.check_schema(schema)
    except SchemaError as exc:
        raise ContractError('{}: invalid JSON Schema: {}'.format(path.name, exc.message))
    return schema


def _prepare(contract_dir: Path, workspace: Path) -> Tuple[Dict[str, str], str, List[str]]:
    contract_dir = Path(contract_dir)
    schema = _load_schema(contract_dir)
    components = load_components(contract_dir / 'components')
    errors = validate(components, schema)
    if errors:
        raise ContractError('\n'.join(errors))
    resolver = TypeResolver(workspace, _load_external(contract_dir))
    pages = {'index.md': render_index(components)}
    for comp in components:
        pages[comp['_slug'] + '.md'] = render_component(comp, resolver)
    return pages, render_dictionary(components), _warnings(components, resolver)


def generate(contract_dir: Path, workspace: Path) -> Dict[str, str]:
    """Return the pages (file name -> content), index.md included."""
    return _prepare(contract_dir, workspace)[0]


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--check', action='store_true', help='do not write, fail if the pages or the dictionary are not up to date')
    parser.add_argument('--contract-dir', type=Path, default=CONTRACT_DIR)
    parser.add_argument('--workspace', type=Path, default=ROOT)
    parser.add_argument('--dictionary', type=Path, default=DICTIONARY_PATH)
    args = parser.parse_args(argv)

    try:
        pages, dictionary, warnings = _prepare(args.contract_dir, args.workspace)
    except ContractError as exc:
        print(exc)
        return 2
    for warning in warnings:
        print(warning, file=sys.stderr)

    pages_dir = args.contract_dir / 'pages'
    existing = sorted(p.name for p in pages_dir.glob('*.md')) if pages_dir.is_dir() else []
    if args.check:
        problems = []
        if not args.dictionary.exists():
            problems.append('missing: ' + args.dictionary.name)
        elif args.dictionary.read_text(encoding='utf-8') != dictionary:
            problems.append('differs: ' + args.dictionary.name)
        for name in sorted(pages):
            path = pages_dir / name
            if not path.exists():
                problems.append('missing: ' + name)
            elif path.read_text(encoding='utf-8') != pages[name]:
                problems.append('differs: ' + name)
        problems += ['stale: ' + name for name in existing if name not in pages]
        for problem in problems:
            print(problem)
        if problems:
            print('The pages or the dictionary are not up to date: run tools/scripts/gen_interface_pages.py')
            return 1
        return 0

    pages_dir.mkdir(parents=True, exist_ok=True)
    for name in existing:
        if name not in pages:
            (pages_dir / name).unlink()
    outputs = [(pages_dir / name, content) for name, content in pages.items()] + [(args.dictionary, dictionary)]
    for path, content in outputs:
        # newline='\n': identical bytes on every platform (Path.write_text has no newline argument in Python 3.8).
        with path.open('w', encoding='utf-8', newline='\n') as f:
            f.write(content)
    return 0


if __name__ == '__main__':
    sys.exit(main())
