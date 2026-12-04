import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import interface_types as t  # noqa: E402

WS = Path(__file__).parent / 'fixtures' / 'ws'


def message(text, package='pkg_a'):
    return t.parse_definition(text, 'message', package)


# --- Parser: fields --------------------------------------------------------------------------------
def test_fields_in_definition_order():
    assert message('int32 temp\nstring name\n') == {
        'fields': [{'name': 'temp', 'type': 'int32'}, {'name': 'name', 'type': 'string'}]}


def test_empty_definition_has_no_field():
    assert message('') == {'fields': []}


def test_variable_array():
    assert message('string[] names')['fields'] == [{'name': 'names', 'type': 'string', 'array': True}]


def test_fixed_length_array():
    assert message('float64[9] covariance')['fields'] == [
        {'name': 'covariance', 'type': 'float64', 'array': True, 'length': 9}]


def test_header_shorthand_is_std_msgs_header():
    assert message('Header header')['fields'] == [{'name': 'header', 'type': 'std_msgs/Header'}]


def test_package_relative_type_is_qualified():
    assert message('Motor[] motors', package='pkg_a')['fields'] == [
        {'name': 'motors', 'type': 'pkg_a/Motor', 'array': True}]


def test_qualified_type_is_kept():
    assert message('geometry_msgs/Point position')['fields'] == [{'name': 'position', 'type': 'geometry_msgs/Point'}]


def test_malformed_line_is_an_error():
    with pytest.raises(t.TypeDefinitionError, match='only_a_type'):
        message('only_a_type')


# --- Parser: doc -----------------------------------------------------------------------------------
def test_doc_is_the_comment_of_the_same_line():
    assert message('int32 temp   # in degrees Celsius ')['fields'] == [
        {'name': 'temp', 'type': 'int32', 'doc': 'in degrees Celsius'}]


def test_comment_above_a_field_is_not_its_doc():
    text = '# Copyright 2020\n\n# Temperatures\nint32 temp\n#\nint32 other #\n'
    assert message(text)['fields'] == [{'name': 'temp', 'type': 'int32'}, {'name': 'other', 'type': 'int32'}]


def test_equal_sign_in_a_comment_does_not_make_a_constant():
    assert message('int32 mode # 1 = auto')['fields'] == [{'name': 'mode', 'type': 'int32', 'doc': '1 = auto'}]


# --- Parser: constants -----------------------------------------------------------------------------
def test_constants_are_typed_and_separate_from_the_fields():
    parsed = message('int8 NORMAL = 0\nint8 LOW=-1 # too low\nfloat32 RATIO=0.5\nbool ON=True\nuint8 OCTAL=010\n'
                     'int8 level\n')
    assert parsed == {
        'fields': [{'name': 'level', 'type': 'int8'}],
        'constants': [{'name': 'NORMAL', 'type': 'int8', 'value': 0},
                      {'name': 'LOW', 'type': 'int8', 'value': -1, 'doc': 'too low'},
                      {'name': 'RATIO', 'type': 'float32', 'value': 0.5},
                      {'name': 'ON', 'type': 'bool', 'value': True},
                      {'name': 'OCTAL', 'type': 'uint8', 'value': 10}]}


def test_no_constants_key_without_constant():
    assert 'constants' not in message('int8 level')


def test_string_constant_keeps_everything_after_the_equal_sign():
    assert message('string PREFIX= tool #1 = gripper ')['constants'] == [
        {'name': 'PREFIX', 'type': 'string', 'value': 'tool #1 = gripper'}]


@pytest.mark.parametrize('line', ['int8 LEVEL=high', 'int8 LEVEL=0x10', 'int8 LEVEL=', 'float32 LEVEL=inf',
                                  'float64 LEVEL=-inf', 'float32 LEVEL=nan'])
def test_bad_constant_value_is_an_error(line):
    # as genmsg: integers are decimal only; inf and nan have no JSON form
    with pytest.raises(t.TypeDefinitionError, match='LEVEL'):
        message(line)


@pytest.mark.parametrize('line', ['= 3', 'int32 = 3', '=', 'int32[] X=3'])
def test_malformed_constant_line_is_an_error(line):
    with pytest.raises(t.TypeDefinitionError, match='cannot read the line'):
        message(line)


def test_catalog_json_refuses_a_value_json_cannot_hold():
    with pytest.raises(ValueError):
        t.render_catalog({'p/T': {'kind': 'message', 'source': 'external', 'fields': [],
                                  'constants': [{'name': 'X', 'type': 'float32', 'value': float('nan')}]}})


# --- Parser: services and actions ------------------------------------------------------------------
def test_service_is_split_in_request_and_response():
    assert t.parse_definition('int32 value # asked\n---\nint8 OK=1\nbool ok\n', 'service', 'pkg_a') == {
        'request': {'fields': [{'name': 'value', 'type': 'int32', 'doc': 'asked'}]},
        'response': {'fields': [{'name': 'ok', 'type': 'bool'}],
                     'constants': [{'name': 'OK', 'type': 'int8', 'value': 1}]}}


def test_service_without_field():
    assert t.parse_definition('---', 'service', 'std_srvs') == {'request': {'fields': []}, 'response': {'fields': []}}


def test_action_is_split_in_goal_result_and_feedback():
    parsed = t.parse_definition('# goal\nMotor motor\n---\nint32 status\n---\nfloat32 progress\n', 'action', 'pkg_a')
    assert parsed == {'goal': {'fields': [{'name': 'motor', 'type': 'pkg_a/Motor'}]},
                      'result': {'fields': [{'name': 'status', 'type': 'int32'}]},
                      'feedback': {'fields': [{'name': 'progress', 'type': 'float32'}]}}


@pytest.mark.parametrize('kind,text', [('message', 'int32 a\n---\nint32 b'), ('service', 'int32 a'),
                                       ('action', 'int32 a\n---\nint32 b')])
def test_wrong_number_of_blocks_is_an_error(kind, text):
    with pytest.raises(t.TypeDefinitionError, match=kind):
        t.parse_definition(text, kind, 'pkg_a')


# --- Scope -----------------------------------------------------------------------------------------
def entry(**changes):
    return dict({'kind': 'topic', 'type': 'pkg_a/Status', 'key': 'alphaStatus', 'name': '/alpha/status'}, **changes)


def test_topics_services_and_actions_are_in_the_catalog():
    assert t.in_catalog(entry())
    assert t.in_catalog(entry(kind='service', type='pkg_a/Do'))
    assert t.in_catalog(entry(kind='action', type='pkg_a/Move'))


def test_parameters_schema_entries_and_wildcard_types_are_not_in_the_catalog():
    assert not t.in_catalog(entry(kind='parameter', type='int'))
    assert not t.in_catalog(entry(schema='string data'))
    assert not t.in_catalog(entry(kind='service', type='rosapi/*'))


def test_catalog_key_of_an_action_is_the_action_type():
    assert t.catalog_key(entry()) == 'pkg_a/Status'
    assert t.catalog_key(entry(kind='action', type='pkg_a/Move')) == 'pkg_a/MoveAction'


COMPONENTS = [
    {'_file': 'alpha.yaml',
     'provides': [entry(), entry(kind='action', type='pkg_a/Move', name='/alpha/move'),
                  entry(kind='parameter', type='int'), entry(schema='string data'),
                  entry(kind='service', type='rosapi/*')],
     'uses': [entry(kind='service', type='pkg_a/Do', name='/beta/do_it'), entry(kind='parameter', type='bool'),
              entry(type='nope/Nope', schema='x'), entry(type='tf/*')]},
    {'_file': 'beta.yaml', 'provides': None},
    {'_file': 'broken.yaml', 'provides': ['text', {'kind': 'topic'}, {'kind': 'topic', 'type': 3, 'name': '/x'},
                                          {'type': 'pkg_a/Status', 'name': '/x'}, {'kind': 'nope', 'type': 'a/B'}],
     'uses': 'text'},
]


def test_catalog_roots_are_the_provides_in_the_catalog():
    assert t.catalog_roots(COMPONENTS) == [('pkg_a/Status', 'message', 'alpha.yaml: /alpha/status'),
                                           ('pkg_a/Move', 'action', 'alpha.yaml: /alpha/move')]


def test_uses_roots_follow_the_same_rule():
    assert t.uses_roots(COMPONENTS) == [('pkg_a/Do', 'service', 'alpha.yaml: /beta/do_it')]


def test_check_definitions_names_the_missing_types_and_who_references_them():
    known = {('pkg_a/Do', 'service'): ('pkg_a/srv/Do.srv', 'x')}
    t.check_definitions([('pkg_a/Do', 'service', 'a')], lambda name, kind: known.get((name, kind)))
    with pytest.raises(t.TypeDefinitionError) as exc:
        t.check_definitions([('pkg_a/Do', 'service', 'a'), ('nope/Nope', 'message', 'alpha.yaml: /n'),
                             ('nope/Nope', 'message', 'beta.yaml: /n'), ('pkg_a/Do', 'message', 'c')],
                            lambda name, kind: known.get((name, kind)))
    assert str(exc.value) == ('nope/Nope: definition not found (referenced by alpha.yaml: /n, beta.yaml: /n)\n'
                              'pkg_a/Do: definition not found (referenced by c)')


# --- Catalog ---------------------------------------------------------------------------------------
DEFINITIONS = {
    ('pkg_a/Status', 'message'): ('pkg_a/msg/Status.msg', 'Header header\nMotor[] motors\nint32 temp # Celsius\n'),
    ('pkg_a/Motor', 'message'): ('pkg_a/msg/Motor.msg', 'string name\ngeometry_msgs/Point position\n'),
    ('std_msgs/Header', 'message'): ('external', 'uint32 seq\ntime stamp\nstring frame_id\n'),
    ('geometry_msgs/Point', 'message'): ('external', 'float64 x\nfloat64 y\nfloat64 z\n'),
    ('pkg_a/Do', 'service'): ('pkg_a/srv/Do.srv', 'int32 value\n---\nbool ok\n'),
    ('pkg_a/Move', 'action'): ('pkg_a/action/Move.action', 'Motor motor\n---\nint32 status\n---\n'),
}


def lookup(type_name, kind):
    return DEFINITIONS.get((type_name, kind))


def test_catalog_holds_the_closure_of_the_nested_types_sorted():
    catalog, _ = t.build_catalog([('pkg_a/Status', 'message', 'alpha.yaml: /alpha/status')], lookup)
    assert list(catalog) == ['geometry_msgs/Point', 'pkg_a/Motor', 'pkg_a/Status', 'std_msgs/Header']
    assert catalog['pkg_a/Status'] == {
        'kind': 'message', 'source': 'pkg_a/msg/Status.msg',
        'fields': [{'name': 'header', 'type': 'std_msgs/Header'},
                   {'name': 'motors', 'type': 'pkg_a/Motor', 'array': True},
                   {'name': 'temp', 'type': 'int32', 'doc': 'Celsius'}]}
    assert catalog['std_msgs/Header']['source'] == 'external'


def test_catalog_service_and_action():
    catalog, _ = t.build_catalog([('pkg_a/Do', 'service', 'x'), ('pkg_a/Move', 'action', 'y')], lookup)
    assert list(catalog) == ['geometry_msgs/Point', 'pkg_a/Do', 'pkg_a/Motor', 'pkg_a/MoveAction']
    assert catalog['pkg_a/Do'] == {'kind': 'service', 'source': 'pkg_a/srv/Do.srv',
                                   'request': {'fields': [{'name': 'value', 'type': 'int32'}]},
                                   'response': {'fields': [{'name': 'ok', 'type': 'bool'}]}}
    assert catalog['pkg_a/MoveAction']['kind'] == 'action'
    assert catalog['pkg_a/MoveAction']['source'] == 'pkg_a/action/Move.action'
    assert catalog['pkg_a/MoveAction']['feedback'] == {'fields': []}


def test_every_field_type_of_the_catalog_is_a_primitive_or_a_catalog_type():
    catalog, _ = t.build_catalog([(name, kind, 'x') for name, kind in DEFINITIONS], lookup)
    for definition in catalog.values():
        for field_type in t.referenced_types(definition):
            assert field_type in catalog
    assert t.referenced_types(catalog['pkg_a/Status']) == ['std_msgs/Header', 'pkg_a/Motor']


def test_catalog_gives_the_raw_definition_of_each_type():
    catalog, texts = t.build_catalog([('pkg_a/Move', 'action', 'x')], lookup)
    assert sorted(texts) == sorted(catalog)
    assert texts['pkg_a/MoveAction'] == 'Motor motor\n---\nint32 status\n---\n'


def test_same_key_as_a_message_and_as_a_service_is_rejected():
    definitions = dict(DEFINITIONS)
    definitions[('pkg_a/Do', 'message')] = ('pkg_a/msg/Do.msg', 'int32 a\n')
    with pytest.raises(t.TypeDefinitionError) as exc:
        t.build_catalog([('pkg_a/Do', 'service', 'beta.yaml: /beta/do_it'),
                         ('pkg_a/Do', 'message', 'alpha.yaml: /alpha/status')],
                        lambda name, kind: definitions.get((name, kind)))
    assert str(exc.value) == ('pkg_a/Do: service for beta.yaml: /beta/do_it and message for '
                              'alpha.yaml: /alpha/status, the catalog has one entry per name')


@pytest.mark.parametrize('action_first', [True, False])
def test_field_type_named_as_an_action_key_is_rejected(action_first):
    definitions = dict(DEFINITIONS)
    definitions[('pkg_a/Wrapper', 'message')] = ('pkg_a/msg/Wrapper.msg', 'MoveAction action\n')
    definitions[('pkg_a/MoveAction', 'message')] = ('pkg_a/msg/MoveAction.msg', 'int32 a\n')
    roots = [('pkg_a/Move', 'action', 'beta.yaml: /beta/move'), ('pkg_a/Wrapper', 'message', 'alpha.yaml: /alpha/w')]
    with pytest.raises(t.TypeDefinitionError) as exc:
        t.build_catalog(roots if action_first else roots[::-1], lambda name, kind: definitions.get((name, kind)))
    assert str(exc.value).startswith('pkg_a/MoveAction: ')
    assert 'action for beta.yaml: /beta/move' in str(exc.value) and 'message for pkg_a/Wrapper' in str(exc.value)


def test_missing_root_type_names_the_type_and_the_interface():
    with pytest.raises(t.TypeDefinitionError) as exc:
        t.build_catalog([('nope/Nope', 'message', 'alpha.yaml: /alpha/status'),
                         ('nope/Nope', 'message', 'beta.yaml: /beta/status')], lookup)
    assert str(exc.value) == ('nope/Nope: definition not found '
                              '(referenced by alpha.yaml: /alpha/status, beta.yaml: /beta/status)')


def test_missing_nested_type_names_the_type_that_references_it():
    definitions = {k: v for k, v in DEFINITIONS.items() if k[0] != 'geometry_msgs/Point'}
    with pytest.raises(t.TypeDefinitionError) as exc:
        t.build_catalog([('pkg_a/Status', 'message', 'alpha.yaml: /alpha/status')],
                        lambda name, kind: definitions.get((name, kind)))
    assert str(exc.value) == 'geometry_msgs/Point: definition not found (referenced by pkg_a/Motor)'


def test_parse_error_names_the_type():
    with pytest.raises(t.TypeDefinitionError, match='^pkg_a/Bad: .*oops'):
        t.build_catalog([('pkg_a/Bad', 'message', 'x')], lambda name, kind: ('pkg_a/msg/Bad.msg', 'oops'))


def test_catalog_json_is_deterministic_and_has_the_primitives():
    catalog, _ = t.build_catalog([('pkg_a/Status', 'message', 'x')], lookup)
    text = t.render_catalog(catalog)
    assert text.endswith('}\n') and '\r' not in text
    data = json.loads(text)
    assert list(data) == ['primitives', 'types']
    assert data['types'] == catalog
    for primitive in ('bool', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64', 'float32',
                      'float64', 'string', 'time', 'duration', 'char', 'byte', 'uint8[]', 'char[]'):
        assert isinstance(data['primitives'][primitive], str)
    assert text.startswith('{\n  "primitives": {\n    "bool": ')


# --- Workspace and external definitions ------------------------------------------------------------
def test_resolver_reads_the_workspace_with_a_relative_source():
    source, text = t.TypeResolver(WS, {}).lookup('pkg_a/Status', 'message')
    assert source == 'pkg_a/msg/Status.msg' and 'int32 temp' in text


def test_resolver_finds_services_and_actions_by_kind():
    r = t.TypeResolver(WS, {})
    assert r.lookup('pkg_a/Do', 'service')[0] == 'pkg_a/srv/Do.srv'
    assert r.lookup('pkg_a/Move', 'action')[0] == 'pkg_a/action/Move.action'
    assert r.lookup('pkg_a/Do', 'message') is None


def test_resolver_falls_back_on_the_external_types():
    assert t.TypeResolver(WS, {'std_msgs/Bool': 'bool data'}).lookup('std_msgs/Bool', 'message') == (
        'external', 'bool data')


def test_resolver_prefers_the_workspace():
    assert t.TypeResolver(WS, {'pkg_a/Motor': 'int8 other'}).lookup('pkg_a/Motor', 'message')[0] == 'pkg_a/msg/Motor.msg'


def test_resolver_unknown_type_is_none():
    assert t.TypeResolver(WS, {}).lookup('nope/Nope', 'message') is None


def test_catalog_from_the_workspace_fixture():
    catalog, _ = t.build_catalog([('pkg_a/Move', 'action', 'x')], t.TypeResolver(WS, {}).lookup)
    assert list(catalog) == ['pkg_a/Motor', 'pkg_a/MoveAction']
    assert catalog['pkg_a/MoveAction']['goal'] == {
        'fields': [{'name': 'motor', 'type': 'pkg_a/Motor', 'doc': 'motor to move'}],
        'constants': [{'name': 'LABEL', 'type': 'string', 'value': 'axis #1'}]}


# --- Types page ------------------------------------------------------------------------------------
@pytest.fixture
def page():
    catalog, texts = t.build_catalog([('pkg_a/Status', 'message', 'x'), ('pkg_a/Do', 'service', 'x'),
                                      ('pkg_a/Move', 'action', 'x'), ('std_msgs/Empty', 'message', 'x')],
                                     t.TypeResolver(WS, DEFINITIONS_EXTERNAL).lookup)
    interfaces = {'pkg_a/Status': [('alphaStatus', 'alpha.md#alphastatus'), ('betaStatus', 'beta.md#betastatus')],
                  'pkg_a/MoveAction': [('moveAlpha', 'alpha.md#movealpha')]}
    return t.render_types_page(catalog, interfaces, texts)


DEFINITIONS_EXTERNAL = {'std_msgs/Header': 'uint32 seq\ntime stamp\nstring frame_id', 'std_msgs/Empty': ''}


def section(page, type_name):
    return page.split('### ' + type_name + '\n')[1].split('\n### ')[0]


def test_anchor_is_the_one_markdown_renderers_build_from_the_heading():
    assert t.type_anchor('niryo_robot_msgs/HardwareStatus') == 'niryo_robot_msgshardwarestatus'


def test_types_page_has_one_section_per_type(page):
    for name in ('pkg_a/Do', 'pkg_a/Motor', 'pkg_a/MoveAction', 'pkg_a/Status', 'std_msgs/Header'):
        assert '\n### {}\n'.format(name) in page
    assert page.index('### pkg_a/Do') < page.index('### pkg_a/Motor') < page.index('### std_msgs/Header')
    assert page.endswith('</details>\n') and 'do not edit' in page


def test_types_page_kind_and_source(page):
    assert 'Message · source `pkg_a/msg/Status.msg`' in section(page, 'pkg_a/Status')
    assert 'Message · external' in section(page, 'std_msgs/Header')
    assert 'Action · source `pkg_a/action/Move.action`' in section(page, 'pkg_a/MoveAction')


def test_types_page_used_by_interfaces_and_types(page):
    assert 'Used by: [`alphaStatus`](alpha.md#alphastatus), [`betaStatus`](beta.md#betastatus)\n' in section(
        page, 'pkg_a/Status')
    assert 'Used by: [`moveAlpha`](alpha.md#movealpha)\n' in section(page, 'pkg_a/MoveAction')
    assert 'Used by: [`pkg_a/MoveAction`](#pkg_amoveaction), [`pkg_a/Status`](#pkg_astatus)' in section(
        page, 'pkg_a/Motor')
    assert 'Used by' not in section(page, 'pkg_a/Do')


def test_types_page_field_table_links_nested_types_and_shows_arrays(page):
    status = section(page, 'pkg_a/Status')
    assert '| Field | Type | Description |\n|---|---|---|\n' in status
    assert '| `header` | [`std_msgs/Header`](#std_msgsheader) |  |' in status
    assert '| `motors` | [`pkg_a/Motor[]`](#pkg_amotor) |  |' in status
    assert '| `temp` | `int32` | in Celsius \\| raw |' in status
    assert '| `covariance` | `float64[9]` |  |' in status


def test_types_page_sub_tables_and_constants(page):
    do = section(page, 'pkg_a/Do')
    assert do.index('**Request**') < do.index('| `value` | `int32` |') < do.index('**Response**')
    move = section(page, 'pkg_a/MoveAction')
    assert move.index('**Goal**') < move.index('**Result**') < move.index('**Feedback**')
    assert '**Feedback**\n\nNo field.' in move
    assert ('| Constant | Type | Value | Description |\n|---|---|---|---|\n'
            '| `LABEL` | `string` | `"axis #1"` |  |\n') in move.split('**Result**')[0]
    assert ('| `NORMAL` | `int8` | `0` |  |\n| `HOT` | `int8` | `1` | above the limit |\n'
            in section(page, 'pkg_a/Status'))
    assert '| Constant |' not in do


def test_types_page_shows_the_raw_definition_collapsed(page):
    # the comments written above the fields are read there; leading and trailing blank lines are dropped
    assert section(page, 'pkg_a/Status').endswith(
        '<details><summary>Raw definition</summary>\n\n```\n# Copyright 2020 Niryo\n\nint8 NORMAL = 0\n'
        'int8 HOT = 1  # above the limit\n\nHeader header\npkg_a/Motor[] motors\nint32 temp  # in Celsius | raw\n'
        'float64[9] covariance\n```\n</details>\n')
    assert '# goal\nstring LABEL=axis #1\n' in section(page, 'pkg_a/MoveAction')
    assert 'Raw definition' not in section(page, 'std_msgs/Empty')


def test_types_page_explains_the_actions(page):
    intro = page.split('## Types')[0]
    assert 'ActionGoal' in intro and 'ActionResult' in intro and 'ActionFeedback' in intro


def test_types_page_lists_the_primitives(page):
    assert '| `uint8[]` | ' in page.split('### ')[0]


def test_types_whose_anchors_collide_are_rejected():
    catalog = {'ab/C': {'kind': 'message', 'source': 'external', 'fields': []},
               'a/bc': {'kind': 'message', 'source': 'external', 'fields': []}}
    with pytest.raises(t.TypeDefinitionError, match='ab/C.*a/bc|a/bc.*ab/C'):
        t.render_types_page(catalog, {}, {})
