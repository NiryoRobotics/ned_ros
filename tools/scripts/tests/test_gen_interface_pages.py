import json
import shutil
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import gen_interface_pages as g  # noqa: E402

OK = Path(__file__).parent / 'fixtures' / 'contract_ok' / 'components'
SCHEMA = json.loads((g.CONTRACT_DIR / 'contract.schema.json').read_text(encoding='utf-8'))


def load(d):
    return g.load_components(d)


@pytest.fixture
def work(tmp_path):
    d = tmp_path / 'components'
    shutil.copytree(str(OK), str(d))
    return d


def edit(path, fn):
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    fn(data)
    path.write_text(yaml.safe_dump(data), encoding='utf-8')


def test_valid_contract_has_no_error():
    assert g.validate(load(OK), SCHEMA) == []


def test_files_loaded_sorted_with_slug():
    comps = load(OK)
    assert [c['_slug'] for c in comps] == ['alpha', 'beta']
    assert [c['_file'] for c in comps] == ['alpha.yaml', 'beta.yaml']


def test_yaml_syntax_error_names_file(work):
    (work / 'alpha.yaml').write_text('component: [unclosed\n', encoding='utf-8')
    with pytest.raises(g.ContractError, match='alpha.yaml'):
        load(work)


def test_bad_enum_reported_with_file(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(kind='topik'))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1
    assert errors[0].startswith('alpha.yaml:') and 'topik' in errors[0]


def test_key_on_uses_entry_rejected(work):
    edit(work / 'alpha.yaml', lambda d: d['uses'][0].update(key='alphaOther'))
    errors = g.validate(load(work), SCHEMA)
    assert errors and all(e.startswith('alpha.yaml:') for e in errors)


def test_duplicate_key_across_files(work):
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(key='alphaStatus'))
    errors = g.validate(load(work), SCHEMA)
    assert any('alphaStatus' in e and 'alpha.yaml' in e and 'beta.yaml' in e for e in errors)


def test_duplicate_key_differing_by_case(work):
    # the page anchors are the lower-cased keys
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(key='alphastatus'))
    errors = g.validate(load(work), SCHEMA)
    assert any('alphastatus' in e and 'alpha.yaml' in e and 'beta.yaml' in e for e in errors)


# --- Nature of the interface in the key -----------------------------------------------------------
TOPIC_SUFFIXES_TEXT = 'Status, Event, List, Stream, Command'


@pytest.mark.parametrize('key', ['alphaStatus', 'alphaEvent', 'alphaList', 'alphaStream', 'alphaCommand'])
def test_published_topic_key_suffixes_accepted(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key=key))
    assert g.validate(load(work), SCHEMA) == []


@pytest.mark.parametrize('key', ['alpha', 'alphaAction', 'alphaFeedback', 'alphaParam', 'getAlpha'])
def test_topic_key_without_nature_suffix_rejected(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key=key))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1
    assert errors[0].startswith('alpha.yaml: key "{}"'.format(key)) and TOPIC_SUFFIXES_TEXT in errors[0]


@pytest.mark.parametrize('key', ['alphaState', 'setAlphaState'])
def test_state_suffix_rejected(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key=key))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1 and 'alpha.yaml' in errors[0] and key in errors[0] and 'Status' in errors[0]


@pytest.mark.parametrize('key', ['alphaCommand', 'alphaStream', 'alphaStatus'])
def test_subscribed_topic_key_suffixes_accepted(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(role='subscribe', key=key))
    assert g.validate(load(work), SCHEMA) == []


@pytest.mark.parametrize('key', ['alphaEvent', 'alphaList'])
def test_subscribed_topic_key_rejects_event_and_list(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(role='subscribe', key=key))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1
    assert errors[0].startswith('alpha.yaml: key "{}"'.format(key)) and 'Command, Stream, Status' in errors[0]


def test_parameter_key_must_end_with_param(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(kind='parameter', role='read', type='int'))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1
    assert errors[0].startswith('alpha.yaml: key "alphaStatus"') and 'Param' in errors[0]
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key='alphaPortParam'))
    assert g.validate(load(work), SCHEMA) == []


@pytest.mark.parametrize('kind', ['service', 'action'])
@pytest.mark.parametrize('key', ['betaStatus', 'betaEvent', 'getBetaList', 'betaStream', 'sendBetaCommand',
                                 'betaParam'])
def test_service_and_action_keys_reject_topic_and_param_suffixes(work, kind, key):
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(key=key, kind=kind))
    errors = g.validate(load(work), SCHEMA)
    assert len(errors) == 1
    assert errors[0].startswith('beta.yaml: key "{}"'.format(key))
    assert TOPIC_SUFFIXES_TEXT + ', Param' in errors[0]


def test_same_name_provided_twice(work):
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(name='/alpha/status', kind='topic',
                                                                 role='publish'))
    errors = g.validate(load(work), SCHEMA)
    assert any('/alpha/status' in e and 'alpha.yaml' in e and 'beta.yaml' in e for e in errors)


def test_same_name_different_kinds_provided_is_fine(work):
    # e.g. /niryo_robot_arm_commander/is_active is both a topic and a service
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(name='/alpha/status'))
    assert g.validate(load(work), SCHEMA) == []


def test_same_name_in_uses_twice_is_fine(work):
    def dup(d):
        d['uses'].append(dict(d['uses'][0], description='Again.'))
    edit(work / 'alpha.yaml', dup)
    assert g.validate(load(work), SCHEMA) == []


@pytest.mark.parametrize('key', ['alpha.status', 'Alpha', 'alpha_status', 'Alpha.Status', '2alpha', ''])
def test_bad_key_format(work, key):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key=key))
    errors = g.validate(load(work), SCHEMA)
    assert errors and errors[0].startswith('alpha.yaml:')


def test_camel_case_key_accepted(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key='alpha2Status'))
    assert g.validate(load(work), SCHEMA) == []


# --- Task 2: type resolution, rendering, CLI -----------------------------------------------------
WS = Path(__file__).parent / 'fixtures' / 'ws'


def test_page_contains_summary_and_entry():
    page = g.render_component(load(OK)[0])
    assert '| [`alphaStatus`](#alphastatus) |' in page
    assert '### alphaStatus' in page
    assert '## Dependencies' in page
    assert 'components/alpha.yaml' in page


def entry_page(**changes):
    comp = load(OK)[0]
    comp['provides'][0].update(changes)
    return g.render_component(comp)


def test_type_links_to_its_section_of_the_types_page():
    page = entry_page(type='pkg_a/Status')
    assert 'Type: [`pkg_a/Status`](types.md#pkg_astatus) · audience: clients' in page
    assert '<summary>Definition' not in page and '<summary>Nested type' not in page


def test_action_type_links_to_the_action_section():
    page = entry_page(key='moveAlpha', kind='action', role='server', type='pkg_a/Move')
    assert 'Type: [`pkg_a/MoveAction`](types.md#pkg_amoveaction) · audience' in page


def test_schema_entry_keeps_its_schema_and_has_no_link():
    page = entry_page(type='pkg_a/Status', schema='string data')
    assert '<details><summary>Schema</summary>\n\n```\nstring data\n```\n</details>' in page
    assert 'Type: `pkg_a/Status` · audience' in page


def test_parameter_and_wildcard_types_have_no_link():
    assert 'Type: `int` · audience' in entry_page(key='alphaPortParam', kind='parameter', role='read', type='int')
    assert 'Type: `rosapi/*` · audience' in entry_page(key='callAlpha', kind='service', role='server', type='rosapi/*')


def test_to_confirm_and_deprecated_badges():
    page = entry_page(to_confirm=['audience'], deprecated='5.9.0')
    assert '⚠ to confirm: audience' in page
    assert '⛔ deprecated: 5.9.0' in page


def test_index_lists_components():
    index = g.render_index(load(OK))
    assert '| [Alpha](alpha.md) | `/alpha` | 1 | 1 |' in index
    assert '| [Beta](beta.md) | `/beta` | 1 | 0 |' in index


def test_index_multi_line_node_stays_on_one_row(work):
    edit(work / 'alpha.yaml', lambda d: d.update(node='/alpha\n(sub-namespace /alpha/sub)'))
    index = g.render_index(load(work))
    row = [line for line in index.splitlines() if line.startswith('| [Alpha]')]
    assert row == ['| [Alpha](alpha.md) | `/alpha`<br>`(sub-namespace /alpha/sub)` | 1 | 1 |']


def test_component_page_multi_line_node(work):
    edit(work / 'alpha.yaml', lambda d: d.update(node='/alpha\n/other'))
    comp = load(work)[0]
    page = g.render_component(comp)
    assert 'Node `/alpha`<br>`/other` · status' in page


def test_cell_escapes_newline_and_pipe():
    assert g._cell('a|b\nc') == 'a\\|b<br>c'


def run(tmp_path, *extra):
    return g.main(list(extra) + ['--contract-dir', str(tmp_path / 'contract'), '--workspace', str(WS),
                                 '--dictionary', str(tmp_path / 'ros_interfaces.json'),
                                 '--types-catalog', str(tmp_path / 'ros_types.json')])


@pytest.fixture
def contract(tmp_path):
    shutil.copytree(str(OK), str(tmp_path / 'contract' / 'components'))
    shutil.copy(str(OK.parent / 'external_types.yaml'), str(tmp_path / 'contract'))
    shutil.copy(str(g.CONTRACT_DIR / 'contract.schema.json'), str(tmp_path / 'contract'))
    return tmp_path


def test_check_passes_after_generate(contract):
    assert run(contract) == 0
    assert (contract / 'contract' / 'pages' / 'index.md').exists()
    assert run(contract, '--check') == 0


def test_check_detects_missing_pages(contract, capsys):
    assert run(contract, '--check') == 1
    assert 'alpha.md' in capsys.readouterr().out


def test_check_detects_stale_page(contract, capsys):
    run(contract)
    (contract / 'contract' / 'components' / 'beta.yaml').unlink()
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert 'beta.md' in capsys.readouterr().out


def test_generate_removes_stale_page(contract):
    run(contract)
    (contract / 'contract' / 'components' / 'beta.yaml').unlink()
    assert run(contract) == 0
    assert not (contract / 'contract' / 'pages' / 'beta.md').exists()


def test_check_detects_edit(contract):
    run(contract)
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d.update(description='Changed.'))
    assert run(contract, '--check') == 1


def test_validation_error_returns_2(contract):
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(kind='topik'))
    assert run(contract) == 2


def test_missing_definition_returns_2_and_names_the_type_and_the_interface(contract, capsys):
    (contract / 'contract' / 'external_types.yaml').write_text('std_msgs/String: string data\n', encoding='utf-8')
    assert run(contract) == 2
    out = capsys.readouterr().out
    assert 'std_srvs/Trigger: definition not found (referenced by beta.yaml: /beta/do_it)' in out
    assert 'update_external_types.py' in out
    assert not (contract / 'contract' / 'pages').exists()


def test_missing_nested_definition_returns_2(contract, capsys):
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Status'))
    (contract / 'contract' / 'external_types.yaml').write_text('std_srvs/Trigger: "---"\n', encoding='utf-8')
    assert run(contract) == 2
    assert 'std_msgs/Header: definition not found (referenced by pkg_a/Status)' in capsys.readouterr().out


def test_missing_definition_of_a_uses_type_returns_2(contract, capsys):
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['uses'][0].update(type='nope/Nope'))
    assert run(contract) == 2
    assert 'nope/Nope: definition not found (referenced by alpha.yaml: /beta/do_it)' in capsys.readouterr().out


def test_uses_type_is_looked_up_with_its_kind(contract, capsys):
    # pkg_a/Motor is a message of the workspace, but alpha uses it as a service
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['uses'][0].update(type='pkg_a/Motor'))
    assert run(contract) == 2
    assert 'pkg_a/Motor: definition not found (referenced by alpha.yaml: /beta/do_it)' in capsys.readouterr().out


def test_uses_parameter_schema_and_wildcard_need_no_definition(contract):
    def change(d):
        use = d['uses'][0]
        d['uses'] = [dict(use, type='nope/Nope', schema='string data'), dict(use, type='nope/*'),
                     dict(use, kind='parameter', role='read', type='int')]
    edit(contract / 'contract' / 'components' / 'alpha.yaml', change)
    assert run(contract) == 0


def test_uses_types_stay_out_of_the_catalog(contract):
    edit(contract / 'contract' / 'components' / 'alpha.yaml',
         lambda d: d['uses'][0].update(kind='topic', role='subscribe', type='std_msgs/Header'))
    assert run(contract) == 0
    assert sorted(json.loads((contract / 'ros_types.json').read_text(encoding='utf-8'))['types']) == [
        'std_msgs/String', 'std_srvs/Trigger']
    assert 'std_msgs/Header' not in (contract / 'contract' / 'pages' / 'types.md').read_text(encoding='utf-8')


def test_schema_and_wildcard_entries_need_no_definition(contract):
    def add(d):
        d['provides'].append(dict(d['provides'][0], key='callBetaApi', name='/beta/*', type='beta_api/*'))
        d['provides'].append(dict(d['provides'][0], key='doBetaWeb', name='/beta/web', type='nope/Nope',
                                  schema='string data'))
    edit(contract / 'contract' / 'components' / 'beta.yaml', add)
    assert run(contract) == 0
    assert sorted(json.loads((contract / 'ros_types.json').read_text(encoding='utf-8'))['types']) == [
        'std_msgs/String', 'std_srvs/Trigger']


@pytest.mark.parametrize('slug', ['types', 'index'])
def test_component_file_named_as_a_generated_page_returns_2(contract, capsys, slug):
    components = contract / 'contract' / 'components'
    (components / 'beta.yaml').rename(components / (slug + '.yaml'))
    assert run(contract) == 2
    assert slug + '.yaml' in capsys.readouterr().out


# --- Robustness of the inputs ---------------------------------------------------------------------
def test_hidden_directories_are_not_indexed(tmp_path):
    ws = tmp_path / 'ws'
    shutil.copytree(str(WS), str(ws))
    hidden = ws / '.claude' / 'worktrees' / 'x' / 'pkg_hidden' / 'msg'
    hidden.mkdir(parents=True)
    (hidden / 'Hidden.msg').write_text('int32 a\n', encoding='utf-8')
    shadow = ws / '.git' / 'pkg_a' / 'msg'
    shadow.mkdir(parents=True)
    (shadow / 'Status.msg').write_text('int32 shadowed\n', encoding='utf-8')
    resolver = g.TypeResolver(ws, {})
    assert resolver.lookup('pkg_hidden/Hidden', 'message') is None
    assert 'int32 temp' in resolver.lookup('pkg_a/Status', 'message')[1]


@pytest.mark.parametrize('content', ['a: [unclosed\n', '- just\n- a list\n', 'std_msgs/Bool: {data: bool}\n'])
def test_bad_external_types_returns_2(contract, capsys, content):
    (contract / 'contract' / 'external_types.yaml').write_text(content, encoding='utf-8')
    assert run(contract) == 2
    assert 'external_types.yaml' in capsys.readouterr().out


@pytest.mark.parametrize('present', [True, False])
def test_no_external_types_is_fine_when_the_workspace_has_every_type(contract, present):
    external = contract / 'contract' / 'external_types.yaml'
    external.write_text('# nothing yet\n', encoding='utf-8') if present else external.unlink()
    def use_the_workspace(d):
        d['provides'][0].update(type='pkg_a/Motor')
        d['uses'][0].update(type='pkg_a/Do')
    edit(contract / 'contract' / 'components' / 'alpha.yaml', use_the_workspace)
    edit(contract / 'contract' / 'components' / 'beta.yaml', lambda d: d['provides'][0].update(type='pkg_a/Do'))
    assert run(contract) == 0


def test_missing_schema_returns_2(contract, capsys):
    (contract / 'contract' / 'contract.schema.json').unlink()
    assert run(contract) == 2
    assert 'contract.schema.json' in capsys.readouterr().out


@pytest.mark.parametrize('content', ['{not json', '{"type": "no_such_type"}', '[]'])
def test_invalid_schema_returns_2(contract, capsys, content):
    (contract / 'contract' / 'contract.schema.json').write_text(content, encoding='utf-8')
    assert run(contract) == 2
    assert 'contract.schema.json' in capsys.readouterr().out


def test_pages_are_written_with_lf_only(contract):
    assert run(contract) == 0
    assert b'\r' not in (contract / 'contract' / 'pages' / 'alpha.md').read_bytes()


# --- Descriptions and details ----------------------------------------------------------------------
@pytest.mark.parametrize('section', ['provides', 'uses'])
def test_details_field_accepted(work, section):
    edit(work / 'alpha.yaml', lambda d: d[section][0].update(details='Refused during a calibration.'))
    assert g.validate(load(work), SCHEMA) == []


def test_empty_details_rejected(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(details=''))
    errors = g.validate(load(work), SCHEMA)
    assert errors and errors[0].startswith('alpha.yaml:')


@pytest.mark.parametrize('section,name', [('provides', '/alpha/status'), ('uses', '/beta/do_it')])
def test_description_longer_than_40_words_rejected(work, section, name):
    edit(work / 'alpha.yaml', lambda d: d[section][0].update(description=' '.join(['word'] * 41)))
    errors = g.validate(load(work), SCHEMA)
    assert errors == ['alpha.yaml: {}: description of 41 words, 40 at most (move the rest to details)'.format(name)]


def test_description_of_40_words_accepted(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(description=' '.join(['word'] * 40)))
    assert g.validate(load(work), SCHEMA) == []


def test_component_description_longer_than_40_words_rejected(work):
    edit(work / 'alpha.yaml', lambda d: d.update(description=' '.join(['word'] * 41)))
    assert g.validate(load(work), SCHEMA) == ['alpha.yaml: component description of 41 words, 40 at most']


def test_component_description_of_40_words_accepted(work):
    edit(work / 'alpha.yaml', lambda d: d.update(description=' '.join(['word'] * 40)))
    assert g.validate(load(work), SCHEMA) == []


def test_details_rendered_collapsed_after_description():
    page = entry_page(details='Refused during a calibration.')
    assert ('Alpha status.\n\n<details><summary>Details</summary>\n\nRefused during a calibration.\n\n</details>\n'
            in page)


def test_no_details_block_without_details():
    assert '<summary>Details</summary>' not in entry_page()



# --- Dictionary of the provided interfaces ---------------------------------------------------------
def dictionary(components):
    return json.loads(g.render_dictionary(components))


def test_dictionary_has_one_section_per_kind():
    assert sorted(dictionary(load(OK))) == ['actions', 'params', 'services', 'topics']


def test_dictionary_entry_by_key_in_its_section():
    d = dictionary(load(OK))
    assert d['topics'] == {'alphaStatus': {'name': '/alpha/status', 'type': 'std_msgs/String', 'models': ['all'],
                                           'availability': ['real', 'sim']}}
    assert d['services'] == {'betaDoIt': {'name': '/beta/do_it', 'type': 'std_srvs/Trigger', 'models': ['all'],
                                          'availability': ['real']}}
    assert d['actions'] == {} and d['params'] == {}


def test_dictionary_leaves_out_the_uses():
    assert '/beta/do_it' not in [e['name'] for e in dictionary(load(OK))['topics'].values()]


def test_dictionary_action_type_is_the_action_type(work):
    edit(work / 'beta.yaml', lambda d: d['provides'][0].update(key='doBeta', kind='action', type='pkg_a/Do'))
    assert dictionary(load(work))['actions']['doBeta']['type'] == 'pkg_a/DoAction'


def test_dictionary_parameter(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(key='alphaPortParam', kind='parameter', role='read',
                                                                  type='int'))
    assert dictionary(load(work))['params']['alphaPortParam']['type'] == 'int'


def test_dictionary_keeps_deprecated(work):
    edit(work / 'alpha.yaml', lambda d: d['provides'][0].update(deprecated='5.9.0, replaced by alphaNewStatus'))
    assert dictionary(load(work))['topics']['alphaStatus']['deprecated'] == '5.9.0, replaced by alphaNewStatus'


def test_dictionary_does_not_depend_on_the_order_of_the_entries(work):
    def add_second(d):
        d['provides'].append(dict(d['provides'][0], key='alphaOtherStatus', name='/alpha/other'))
    edit(work / 'alpha.yaml', add_second)
    before = g.render_dictionary(load(work))
    edit(work / 'alpha.yaml', lambda d: d['provides'].reverse())
    assert g.render_dictionary(load(work)) == before
    assert before.endswith('\n')


def test_check_detects_missing_dictionary(contract, capsys):
    assert run(contract) == 0
    (contract / 'ros_interfaces.json').unlink()
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert 'ros_interfaces.json' in capsys.readouterr().out


def test_check_detects_stale_dictionary(contract, capsys):
    assert run(contract) == 0
    edit(contract / 'contract' / 'components' / 'beta.yaml', lambda d: d['provides'][0].update(name='/beta/do'))
    # the pages differ too: regenerate them alone to see the dictionary in the report
    for name, content in g.generate(contract / 'contract', WS).items():
        (contract / 'contract' / 'pages' / name).write_text(content, encoding='utf-8')
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert capsys.readouterr().out.startswith('differs: ros_interfaces.json')


def test_generate_writes_the_dictionary_with_lf_only(contract):
    assert run(contract) == 0
    content = (contract / 'ros_interfaces.json').read_bytes()
    assert b'\r' not in content and json.loads(content.decode('utf-8'))['services']['betaDoIt']['name'] == '/beta/do_it'


# --- Types catalog -----------------------------------------------------------------------------------
def catalog(contract):
    return json.loads((contract / 'ros_types.json').read_text(encoding='utf-8'))


def test_generate_writes_the_catalog_and_the_types_page(contract):
    assert run(contract) == 0
    assert b'\r' not in (contract / 'ros_types.json').read_bytes()
    assert catalog(contract)['types'] == {
        'std_msgs/String': {'kind': 'message', 'source': 'external', 'fields': [{'name': 'data', 'type': 'string'}]},
        'std_srvs/Trigger': {'kind': 'service', 'source': 'external', 'request': {'fields': []},
                             'response': {'fields': [{'name': 'success', 'type': 'bool'},
                                                     {'name': 'message', 'type': 'string'}]}}}
    types_page = (contract / 'contract' / 'pages' / 'types.md').read_text(encoding='utf-8')
    assert '### std_msgs/String\n\nMessage · external  \nUsed by: [`alphaStatus`](alpha.md#alphastatus)\n' in types_page
    assert '[`std_msgs/String`](types.md#std_msgsstring)' in (contract / 'contract' / 'pages' / 'alpha.md').read_text(
        encoding='utf-8')


def test_catalog_keys_are_the_types_of_the_dictionary(contract):
    components = contract / 'contract' / 'components'
    edit(components / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Status'))
    edit(components / 'beta.yaml', lambda d: d['provides'][0].update(key='moveBeta', kind='action', type='pkg_a/Move'))
    assert run(contract) == 0
    dictionary_types = {item['type'] for section in ('topics', 'services', 'actions')
                        for item in json.loads((contract / 'ros_interfaces.json').read_text())[section].values()}
    types = catalog(contract)['types']
    assert dictionary_types == {'pkg_a/Status', 'pkg_a/MoveAction'} and dictionary_types <= set(types)
    assert sorted(types) == ['pkg_a/Motor', 'pkg_a/MoveAction', 'pkg_a/Status', 'std_msgs/Header']
    assert types['pkg_a/Status']['source'] == 'pkg_a/msg/Status.msg'


def test_check_detects_missing_catalog(contract, capsys):
    assert run(contract) == 0
    (contract / 'ros_types.json').unlink()
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert 'missing: ros_types.json' in capsys.readouterr().out


def test_check_detects_stale_catalog_and_types_page(contract, capsys):
    assert run(contract) == 0
    with (contract / 'contract' / 'external_types.yaml').open('a', encoding='utf-8') as f:
        f.write('std_msgs/String: |-\n  string data\n  int32 added\n')
    capsys.readouterr()
    assert run(contract, '--check') == 1
    out = capsys.readouterr().out
    assert 'differs: ros_types.json' in out and 'differs: types.md' in out
    assert 'differs: ros_interfaces.json' not in out and 'alpha.md' not in out


def test_check_detects_missing_types_page(contract, capsys):
    assert run(contract) == 0
    (contract / 'contract' / 'pages' / 'types.md').unlink()
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert 'missing: types.md' in capsys.readouterr().out


def test_check_detects_a_definition_file_edited_alone(contract, capsys):
    ws = contract / 'ws'
    shutil.copytree(str(WS), str(ws))
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Status'))
    args = ['--contract-dir', str(contract / 'contract'), '--workspace', str(ws),
            '--dictionary', str(contract / 'ros_interfaces.json'), '--types-catalog', str(contract / 'ros_types.json')]
    assert g.main(args) == 0 and g.main(args + ['--check']) == 0
    with (ws / 'pkg_a' / 'msg' / 'Motor.msg').open('a', encoding='utf-8') as f:
        f.write('float32 torque  # in N.m\n')
    capsys.readouterr()
    assert g.main(args + ['--check']) == 1
    out = capsys.readouterr().out
    assert 'differs: ros_types.json' in out and 'differs: types.md' in out and 'ros_interfaces.json' not in out


def test_unreadable_definition_file_returns_2(contract, capsys):
    ws = contract / 'ws'
    shutil.copytree(str(WS), str(ws))
    (ws / 'pkg_a' / 'msg' / 'Motor.msg').write_text('= 3\n', encoding='utf-8')
    edit(contract / 'contract' / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Motor'))
    assert g.main(['--contract-dir', str(contract / 'contract'), '--workspace', str(ws),
                   '--dictionary', str(contract / 'ros_interfaces.json'),
                   '--types-catalog', str(contract / 'ros_types.json')]) == 2
    assert 'pkg_a/Motor: cannot read the line "= 3"' in capsys.readouterr().out
