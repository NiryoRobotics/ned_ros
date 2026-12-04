import shutil
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import update_external_types as u  # noqa: E402

FIXTURES = Path(__file__).parent / 'fixtures'
WS = FIXTURES / 'ws'

SHARE = {
    'std_msgs/msg/Header.msg': '# Standard metadata  \nuint32 seq\n#Frame\nstring frame_id # the frame\t\n\n',
    'std_msgs/msg/String.msg': 'string data\n',
    'std_msgs/msg/Empty.msg': '',
    'std_msgs/msg/Unused.msg': 'int8 unused\n',
    'std_srvs/srv/Trigger.srv': '---\nbool success   # indicate successful run of triggered service\nstring message\n',
    'geometry_msgs/msg/Point.msg': 'float64 x\nfloat64 y\nfloat64 z\n',
    'geometry_msgs/msg/PointStamped.msg': '\nHeader header\nPoint point\n',
    'ext_msgs/action/Follow.action': 'geometry_msgs/PointStamped target\n---\n---\nstring LABEL=a #1\n',
    # a copy of a workspace type in the ROS installation is not an external type
    'pkg_a/msg/Motor.msg': 'int8 installed_copy\n',
}


@pytest.fixture
def share(tmp_path):
    for name, text in SHARE.items():
        path = tmp_path / 'share' / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding='utf-8')
    return tmp_path / 'share'


@pytest.fixture
def contract(tmp_path):
    shutil.copytree(str(FIXTURES / 'contract_ok' / 'components'), str(tmp_path / 'contract' / 'components'))
    return tmp_path / 'contract'


def edit(path, fn):
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    fn(data)
    path.write_text(yaml.safe_dump(data), encoding='utf-8')


def run(contract, share):
    return u.main(['--contract-dir', str(contract), '--workspace', str(WS), '--ros-share', str(share)])


def external(contract):
    return yaml.safe_load((contract / 'external_types.yaml').read_text(encoding='utf-8'))


def test_writes_the_types_of_the_provides_with_their_comments(contract, share):
    assert run(contract, share) == 0
    assert external(contract) == {'std_msgs/String': 'string data',
                                  'std_srvs/Trigger': '---\nbool success   # indicate successful run of triggered '
                                                      'service\nstring message'}


def test_closure_of_the_external_types_reached_through_the_workspace_types(contract, share):
    edit(contract / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Status'))
    assert run(contract, share) == 0
    types = external(contract)
    assert sorted(types) == ['std_msgs/Header', 'std_srvs/Trigger']
    # trailing whitespace is the only thing removed
    assert types['std_msgs/Header'] == '# Standard metadata\nuint32 seq\n#Frame\nstring frame_id # the frame'


def test_external_action_is_keyed_by_its_base_name_and_brings_its_nested_types(contract, share):
    edit(contract / 'components' / 'beta.yaml',
         lambda d: d['provides'][0].update(key='followBeta', kind='action', type='ext_msgs/Follow'))
    assert run(contract, share) == 0
    types = external(contract)
    assert sorted(types) == ['ext_msgs/Follow', 'geometry_msgs/Point', 'geometry_msgs/PointStamped',
                             'std_msgs/Header', 'std_msgs/String', 'std_srvs/Trigger']
    assert types['ext_msgs/Follow'] == 'geometry_msgs/PointStamped target\n---\n---\nstring LABEL=a #1'
    assert types['geometry_msgs/PointStamped'] == '\nHeader header\nPoint point'


def test_schema_and_wildcard_entries_are_left_out(contract, share):
    def change(d):
        d['provides'][0].update(type='nope/Nope', schema='string data')
        d['provides'].append(dict(d['provides'][0], key='callAlphaApi', type='alpha_api/*', schema=None))
        d['uses'] = [dict(d['uses'][0], type='nope/Other', schema='x'), dict(d['uses'][0], type='nope/*'),
                     dict(d['uses'][0], kind='parameter', type='int')]
    edit(contract / 'components' / 'alpha.yaml', change)
    assert run(contract, share) == 0
    assert sorted(external(contract)) == ['std_srvs/Trigger']


def test_type_of_a_uses_is_written_alone_without_the_types_it_nests(contract, share):
    edit(contract / 'components' / 'alpha.yaml',
         lambda d: d['uses'][0].update(kind='topic', role='subscribe', type='geometry_msgs/PointStamped'))
    assert run(contract, share) == 0
    types = external(contract)
    assert sorted(types) == ['geometry_msgs/PointStamped', 'std_msgs/String', 'std_srvs/Trigger']
    assert types['geometry_msgs/PointStamped'] == '\nHeader header\nPoint point'


def test_workspace_type_of_a_uses_is_not_written(contract, share):
    edit(contract / 'components' / 'alpha.yaml',
         lambda d: d['uses'][0].update(kind='topic', role='subscribe', type='pkg_a/Motor'))
    assert run(contract, share) == 0
    assert sorted(external(contract)) == ['std_msgs/String', 'std_srvs/Trigger']


def test_uses_type_missing_from_the_ros_installation_returns_2(contract, share, capsys):
    edit(contract / 'components' / 'alpha.yaml', lambda d: d['uses'][0].update(type='nope/Other'))
    assert run(contract, share) == 2
    assert 'nope/Other: definition not found (referenced by alpha.yaml: /beta/do_it)' in capsys.readouterr().out
    assert not (contract / 'external_types.yaml').exists()


def test_malformed_entries_do_not_crash(contract, share):
    def change(d):
        d['provides'] += ['text', {'kind': 'topic'}, {'type': 'std_msgs/Unused'}]
        d['uses'] = None
    edit(contract / 'components' / 'alpha.yaml', change)
    assert run(contract, share) == 0
    assert sorted(external(contract)) == ['std_msgs/String', 'std_srvs/Trigger']


@pytest.mark.parametrize('content', ['- a list\n', 'component: [unclosed\n', ''])
def test_malformed_component_file_returns_2(contract, share, capsys, content):
    (contract / 'components' / 'alpha.yaml').write_text(content, encoding='utf-8')
    assert run(contract, share) == 2
    assert 'alpha.yaml' in capsys.readouterr().out


def test_file_is_sorted_in_literal_blocks_and_stable(contract, share):
    edit(contract / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='std_msgs/Empty'))
    assert run(contract, share) == 0
    content = (contract / 'external_types.yaml').read_bytes()
    text = content.decode('utf-8')
    assert b'\r' not in content and text.startswith('# ') and text.endswith('string message\n')
    assert 'std_msgs/Empty: ""\nstd_srvs/Trigger: |-\n  ---\n  bool success' in text
    assert run(contract, share) == 0
    assert (contract / 'external_types.yaml').read_bytes() == content


def test_type_missing_from_the_ros_installation_returns_2_and_writes_nothing(contract, share, capsys):
    edit(contract / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='nope/Nope'))
    assert run(contract, share) == 2
    assert 'nope/Nope: definition not found (referenced by alpha.yaml: /alpha/status)' in capsys.readouterr().out
    assert not (contract / 'external_types.yaml').exists()


def test_missing_ros_installation_returns_2(contract, tmp_path, capsys):
    assert run(contract, tmp_path / 'no_ros') == 2
    assert 'no_ros' in capsys.readouterr().out


def test_generated_file_feeds_the_generator(contract, share, tmp_path):
    import gen_interface_pages as g
    shutil.copy(str(g.CONTRACT_DIR / 'contract.schema.json'), str(contract))
    edit(contract / 'components' / 'alpha.yaml', lambda d: d['provides'][0].update(type='pkg_a/Status'))
    assert run(contract, share) == 0
    assert g.main(['--contract-dir', str(contract), '--workspace', str(WS),
                   '--dictionary', str(tmp_path / 'ros_interfaces.json'),
                   '--types-catalog', str(tmp_path / 'ros_types.json')]) == 0
