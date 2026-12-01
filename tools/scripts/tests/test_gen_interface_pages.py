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


@pytest.fixture
def r():
    return g.TypeResolver(WS, {})


def test_definition_from_workspace(r):
    assert 'int32 temp' in r.definition('pkg_a/Status', 'topic')
    assert 'Copyright' not in r.definition('pkg_a/Status', 'topic')


def test_definition_from_external():
    assert g.TypeResolver(WS, {'std_msgs/Bool': 'bool data'}).definition('std_msgs/Bool', 'topic') == 'bool data'


def test_unknown_type_is_none(r):
    assert r.definition('nope/Nope', 'topic') is None


def test_parameter_has_no_definition(r):
    assert r.definition('pkg_a/Status', 'parameter') is None


def test_nested_types(r):
    assert r.nested('pkg_a/Status', 'topic') == ['pkg_a/Motor']


def test_page_contains_summary_and_entry(r):
    page = g.render_component(load(OK)[0], r)
    assert '| [`alphaStatus`](#alphastatus) |' in page
    assert '### alphaStatus' in page
    assert '## Dependencies' in page
    assert 'components/alpha.yaml' in page


def entry_page(r, **changes):
    comp = load(OK)[0]
    comp['provides'][0].update(changes)
    return g.render_component(comp, r)


def test_workspace_definition_in_page(r):
    page = entry_page(r, type='pkg_a/Status')
    assert 'int32 temp' in page and 'string name' in page


def test_schema_field_overrides_resolution(r):
    assert 'string data' in entry_page(r, type='pkg_a/Status', schema='string data')


def test_missing_definition_rendered(r):
    assert 'definition not found' in entry_page(r, type='nope/Nope')


def test_to_confirm_and_deprecated_badges(r):
    page = entry_page(r, to_confirm=['audience'], deprecated='5.9.0')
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
    page = g.render_component(comp, g.TypeResolver(WS, {}))
    assert 'Node `/alpha`<br>`/other` · status' in page


def test_cell_escapes_newline_and_pipe():
    assert g._cell('a|b\nc') == 'a\\|b<br>c'


def run(tmp_path, *extra):
    return g.main(list(extra) + ['--contract-dir', str(tmp_path / 'contract'), '--workspace', str(WS),
                                 '--dictionary', str(tmp_path / 'ros_interfaces.json')])


@pytest.fixture
def contract(tmp_path):
    shutil.copytree(str(OK), str(tmp_path / 'contract' / 'components'))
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


def test_unresolved_type_warns_on_stderr(contract, capsys):
    assert run(contract) == 0
    assert 'WARNING: alpha.yaml: /alpha/status: definition of std_msgs/String not found' in capsys.readouterr().err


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
    assert resolver.definition('pkg_hidden/Hidden', 'topic') is None
    assert 'int32 temp' in resolver.definition('pkg_a/Status', 'topic')


@pytest.mark.parametrize('content', ['a: [unclosed\n', '- just\n- a list\n', 'std_msgs/Bool: {data: bool}\n'])
def test_bad_external_types_returns_2(contract, capsys, content):
    (contract / 'contract' / 'external_types.yaml').write_text(content, encoding='utf-8')
    assert run(contract) == 2
    assert 'external_types.yaml' in capsys.readouterr().out


def test_empty_external_types_is_fine(contract):
    (contract / 'contract' / 'external_types.yaml').write_text('# nothing yet\n', encoding='utf-8')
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


def test_details_rendered_collapsed_after_description(r):
    page = entry_page(r, details='Refused during a calibration.')
    assert ('Alpha status.\n\n<details><summary>Details</summary>\n\nRefused during a calibration.\n\n</details>\n'
            in page)


def test_no_details_block_without_details(r):
    assert '<summary>Details</summary>' not in entry_page(r)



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
    pages_only = g.generate(contract / 'contract', WS)
    for name, content in pages_only.items():
        (contract / 'contract' / 'pages' / name).write_text(content, encoding='utf-8')
    capsys.readouterr()
    assert run(contract, '--check') == 1
    assert capsys.readouterr().out.startswith('differs: ros_interfaces.json')


def test_generate_writes_the_dictionary_with_lf_only(contract):
    assert run(contract) == 0
    content = (contract / 'ros_interfaces.json').read_bytes()
    assert b'\r' not in content and json.loads(content.decode('utf-8'))['services']['betaDoIt']['name'] == '/beta/do_it'
