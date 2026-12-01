# Interface Contract Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the generated Excel API inventory with a hand-maintained YAML interface contract (one file per ROS component), a generator that validates it and renders internal Markdown pages, a maintenance README and a CI check.

**Architecture:** `docs/interface_contract/components/*.yaml` is the source. `tools/scripts/gen_interface_pages.py` loads it, validates it (JSON Schema + cross-file rules), resolves type definitions from the `.msg/.srv/.action` files of the repo and from `external_types.yaml`, and writes `pages/*.md` (or, with `--check`, fails when they are stale). A one-shot `tools/scripts/migrate_inventory_to_yaml.py` creates the YAML from the inventory of `tools/scripts/gen_api_xlsx.py`.

**Tech Stack:** Python 3.8+, PyYAML, jsonschema, pytest, GitLab CI.

**Spec:** `docs/superpowers/specs/2026-11-30-interface-contract-design.md`

## Global Constraints

- Python 3.8 compatible (CI image is ROS Noetic): no `list[str]` / `X | Y` annotations, no `match`; use `typing`.
- Dependencies limited to PyYAML and jsonschema (+ pytest for tests).
- Rendered pages must be byte-identical on every machine: never read `/opt/ros`, sort nothing by filesystem order (sort file lists by name), no timestamps in pages.
- Enums (exact): kind `topic|service|action|parameter`; role `publish|subscribe|server|client|read|read_write`; models `all|niryo_one|ned|ned2|ned3_pro`; audience `clients|system_software|modbus|internal|debug|simulation|deprecated_models`; availability `real|sim`; status `active|obsolete`; to_confirm items `audience|models|availability`.
- Key regex: `^[a-z0-9_]+(\.[a-z0-9_]+)+$`.
- Only ROS components: sheets `User interface TCP` and `Modbus registers` are excluded; rows of kind `WebSocket` are skipped.
- Do not touch `docs/packages/`, `docs/conf.py`, the `pages` / `build_ned2_docs` CI jobs, `docs/specs/*.md`.
- NEVER commit (user decision): `tools/scripts/gen_api_xlsx.py`, `docs/specs/Ned stack API.xlsx`, `docs/specs/interface_contract_spike/`, `tools/scripts/migrate_inventory_to_yaml.py`, `tools/scripts/tests/test_migrate_inventory.py`, nor anything else under `docs/specs/`, `architecture/`, `.devcontainer/windows/`, `.gitattributes`. Always `git add` explicit paths, never `git add -A` / `.`.
- Nothing is deleted by this plan: the user removes the local-only files himself after the review.

## Review Focus

- Strings with YAML-significant characters (`: `, `#`, `[`, leading `*`, quotes, `<id>`) in names, rates or descriptions: the emitted YAML must load back to the same values (Task 3 roundtrip test over the whole inventory).
- A YAML file with a syntax error or a wrong enum: the generator must name the file (and the jsonschema path) instead of a traceback (Task 1 tests).
- A type with no definition anywhere: page shows "definition not found", generation still succeeds, a warning is printed (Task 2 test).
- A component file deleted: `--check` must report its stale page in `pages/` (Task 2 test).
- Interfaces lost in migration: count of migrated rows (provides + uses) must equal inventory ROS rows minus skipped WebSocket rows (Task 3 verification step).

---

### Task 1: Contract schema, loading and validation

**Files:**
- Create: `docs/interface_contract/contract.schema.json`
- Create: `tools/scripts/gen_interface_pages.py` (loading + validation part)
- Test: `tools/scripts/tests/test_gen_interface_pages.py`, fixtures in `tools/scripts/tests/fixtures/contract_ok/components/{alpha,beta}.yaml`

**Interfaces:**
- Produces:
  - `load_components(components_dir: Path) -> List[dict]`: files sorted by name; each dict gets `_file` (file name) and `_slug` (stem). Raises `ContractError(msg)` naming the file on YAML syntax error.
  - `validate(components: List[dict], schema: dict) -> List[str]`: error strings `"<file>: <message>"`, empty when valid.
  - `class ContractError(Exception)`.
  - `CONTRACT_DIR = ROOT / 'docs' / 'interface_contract'`, `ROOT = Path(__file__).resolve().parents[2]`.

- [ ] **Step 1: Write the schema** `contract.schema.json` (draft-07): top-level required `component, node, status, owner, description, provides, uses`; `additionalProperties: false` at every level. `provides` items require `key, tags, name, kind, role, type, models, audience, availability, description`; `uses` items require `name, kind, role, type, models, audience, description` and must NOT have `key/tags/availability` (additionalProperties false). Optional on both: `rate` (string), `latched` (bool), `queue_size` (int ≥ 0), `qos_note`, `schema`, `example`, `to_confirm`, `deprecated` (strings / enum list). `type` is a string (may be empty for parameters). Enums and key regex from Global Constraints; `tags` items `^[a-z0-9_]+$`; arrays `uniqueItems: true`; `audience` may be empty, `models` / `availability` minItems 1.

- [ ] **Step 2: Write fixtures and failing tests**

Fixtures: `alpha.yaml` (1 provides topic + 1 uses service), `beta.yaml` (1 provides service). Tests (each builds its broken variant in `tmp_path` from the fixtures):

```python
def test_valid_contract_has_no_error():           assert validate(load(OK), SCHEMA) == []
def test_files_loaded_sorted_with_slug():         assert [c['_slug'] for c in comps] == ['alpha', 'beta']
def test_yaml_syntax_error_names_file():          with pytest.raises(ContractError, match='alpha.yaml'): ...
def test_bad_enum_reported_with_file():           # kind: 'topik' -> one error starting with 'alpha.yaml:' and containing 'topik'
def test_key_on_uses_entry_rejected():            # uses item with key -> error
def test_duplicate_key_across_files():            # beta reuses alpha's key -> error containing the key and both file names
def test_same_name_provided_twice():              # beta provides alpha's name -> error containing the name and both file names
def test_same_name_in_uses_twice_is_fine():       # two uses with same name -> []
def test_bad_key_format():                        # key 'Alpha.Status' -> error
```

- [ ] **Step 3: Run** `python3 -m pytest tools/scripts/tests -q` → FAIL (module missing).

- [ ] **Step 4: Implement** `load_components`, `validate`, `ContractError` in `gen_interface_pages.py` (jsonschema `Draft7Validator.iter_errors`, sorted by path, message prefixed with file and `/`-joined path; then cross-file rules).

- [ ] **Step 5: Run** the tests → PASS.

- [ ] **Step 6: Commit** `feat(interface-contract): add the contract schema and its validation`.

### Task 2: Type resolution, page rendering, CLI with `--check`

**Files:**
- Modify: `tools/scripts/gen_interface_pages.py`
- Create: `docs/interface_contract/external_types.yaml` (empty mapping `{}` for now; filled in Task 3)
- Test: `tools/scripts/tests/test_gen_interface_pages.py`, fixture `tools/scripts/tests/fixtures/ws/` (a fake workspace: `pkg_a/msg/Status.msg` containing `pkg_a/Motor[] motors` + `int32 temp`, `pkg_a/msg/Motor.msg`, `pkg_a/srv/Do.srv`)

**Interfaces:**
- Consumes: Task 1 functions.
- Produces:
  - `class TypeResolver(workspace: Path, external: Dict[str, str])` with `definition(type_name: str, kind: str) -> Optional[str]` and `nested(type_name: str, kind: str) -> List[str]` (workspace message types referenced recursively, in first-seen order). Index rules copied from `index_interfaces` / `read_definition` / `nested_types` of `gen_api_xlsx.py` (skip paths containing `ros-foxglove-bridge`, `docs`, `build`, `devel`, `install`, `fixtures`; parent dir must be `msg|srv|action`; strip leading copyright lines; collapse blank runs). kind `topic`→msg, `service`→srv, `action`→action, `parameter`→none.
  - `render_component(component: dict, resolver: TypeResolver) -> str`, `render_index(components: List[dict]) -> str`.
  - `generate(contract_dir: Path, workspace: Path) -> Dict[str, str]` (page file name → content, `index.md` included); `main(argv: Optional[List[str]] = None) -> int` with options `--check`, `--contract-dir`, `--workspace`. Writes `pages/` (deleting `*.md` no longer generated) or, with `--check`, prints every missing / differing / stale page and returns 1. Validation errors → print them, return 2. Unresolved types → `WARNING: <file>: <name>: definition of <type> not found` on stderr, return code unaffected.

- [ ] **Step 1: Write failing tests**

```python
def test_definition_from_workspace():            assert 'int32 temp' in r.definition('pkg_a/Status', 'topic')
def test_definition_from_external():             assert TypeResolver(WS, {'std_msgs/Bool': 'bool data'}).definition('std_msgs/Bool', 'topic') == 'bool data'
def test_unknown_type_is_none():                 assert r.definition('nope/Nope', 'topic') is None
def test_nested_types():                         assert r.nested('pkg_a/Status', 'topic') == ['pkg_a/Motor']
def test_page_contains_summary_and_entry():      # render_component(alpha) contains '| [`alpha.status`](#alphastatus) |', '### alpha.status', 'int32 temp', '## Dependencies'
def test_schema_field_overrides_resolution():   # provides entry with schema: 'string data' -> page contains 'string data'
def test_missing_definition_rendered():          # type nope/Nope -> page contains 'definition not found'
def test_to_confirm_and_deprecated_badges():     # page contains '⚠ to confirm: audience' and '⛔ deprecated: 5.9.0'
def test_check_passes_after_generate(tmp_path):  # main([... ]) == 0 then main(['--check', ...]) == 0
def test_check_detects_stale_page(tmp_path):     # generate, delete beta.yaml -> main(['--check', ...]) == 1, 'beta.md' in captured output
def test_check_detects_edit(tmp_path):           # generate, edit alpha description -> --check == 1
def test_validation_error_returns_2(tmp_path):   # bad enum -> main([...]) == 2
def test_index_lists_components():               # render_index -> one row per component with provides / uses counts
```

- [ ] **Step 2: Run** → FAIL.

- [ ] **Step 3: Implement.** Page layout = the spike page (`docs/specs/interface_contract_spike/hardware_interface.md`) in English, with: header (component, node, status, owner, description, "Generated from `components/<slug>.yaml` — do not edit"), summary table `Key | Kind | Name | Models | Real / Sim`, one `### <key>` section per provides (tags as `` `#tag` ``, kind/role/rate, latched/queue/qos_note line when present, type, audience, badges, description, example in a code block, definition in `<details>` then each nested type in its own `<details>`), `## Dependencies` table `Name | Kind | Role | Type | Audience`. Anchor = key with `.` removed. Index: title, link to README, table `Component | Node | Provides | Uses` sorted by file name, legend of the enums.

- [ ] **Step 4: Run** → PASS.

- [ ] **Step 5: Commit** `feat(interface-contract): render the contract pages and check they are up to date`.

### Task 3: Migration of the inventory

**Files:**
- Create: `tools/scripts/migrate_inventory_to_yaml.py` (one-shot, deleted in Task 5)
- Test: `tools/scripts/tests/test_migrate_inventory.py`
- Generated: `docs/interface_contract/components/*.yaml`, `docs/interface_contract/external_types.yaml`, `docs/interface_contract/pages/*.md`

**Interfaces:**
- Consumes: `gen_api_xlsx` imported with `openpyxl` stubbed (same stub as `docs/specs/interface_contract_spike/spike.py`); `docs/packages/descriptions.yaml` (top-level sections `topics`, `services`, `actions`, `parameters`… each `name: description`); Task 2 `main()`.
- Produces (pure functions, tested):
  - `parse_queue(text: str) -> dict` → `{}` for `N/A`; `'Latched, queue 10'` → `{'latched': True, 'queue_size': 10}`; `'Not latched'` → `{'latched': False}`; `'queue 1'` → `{'queue_size': 1}`; anything else → `{'qos_note': text}`.
  - `split_tbc(value: str, mapping: Dict[str, str]) -> Tuple[List[str], bool]` → maps comma-separated inventory labels to enum values, bool = a `(to confirm)` marker was present. Model map: `All→all, Niryo One→niryo_one, Ned→ned, Ned2→ned2, Ned3 Pro→ned3_pro`. Audience map: `Clients→clients, system-software→system_software, Modbus→modbus, Internal→internal, Debug→debug, Simulation→simulation, Deprecated models→deprecated_models`; empty string → `[]`. Unknown label → `ValueError`.
  - `is_provided(row, sheet, published_names: Set[str]) -> bool` per the spec rules (publish / server / action server; parameter under one of the sheet's node namespaces, nodes = `sheet['nodes']` split on newlines, text after a space dropped; subscribe when no PUB row of that name in any sheet and the name does not end with `/goal|/result|/feedback|/status|/cancel`).
  - `make_key(slug: str, name: str, used: Set[str]) -> str`: segments of the name lowercased, non `[a-z0-9_]` → `_`, stripped of `_`; try `slug.<last>`, then `slug.<last two>`…; raise `ValueError` if all collide.
  - `availability(sheet_name: str, name: str, audience: List[str]) -> List[str]`: `['real']` for sheet `Modbus` or names under `/niryo_robot/info/`; `['sim']` if `simulation` in audience; else `['real', 'sim']`.
  - `dump_component(c: dict) -> str`: YAML emitter keeping the field order of the spec, block style, descriptions folded (`>`, width 100), `schema` / multi-line `example` literal (`|`); every other scalar emitted plain only if `yaml.safe_load('k: ' + s)['k'] == s`, else as `json.dumps(s)`. Header comment: `# Interface contract: <component>. Maintained by hand, see ../README.md`.
  - `migrate(out_dir: Path) -> Report` where `Report` holds `rows_in`, `rows_out`, `skipped` (list of `(sheet, name, reason)`), `moved_to_uses` (duplicate providers), `descriptions_from_yaml` (count).

- [ ] **Step 1: Write failing tests** — one per function above with the exact examples given, plus:

```python
def test_dump_roundtrip_whole_inventory(tmp_path):
    report = migrate(tmp_path)
    for f in sorted(tmp_path.glob('*.yaml')):
        loaded = yaml.safe_load(f.read_text())
        assert validate([dict(loaded, _file=f.name, _slug=f.stem)], SCHEMA) == []
    assert report.rows_out == report.rows_in - len([s for s in report.skipped if s[2] == 'websocket'])

def test_roundtrip_special_chars():  # description 'a: b # c [d] "e" <id>', rate '2 Hz (x: y)' survive dump -> safe_load
def test_duplicate_provider_goes_to_uses():  # custom_button_status provided only by 'end_effector_interface'
```

- [ ] **Step 2: Run** → FAIL. **Step 3: Implement.** Sheet slug = sheet name lowercased, non-alnum → `_` (e.g. `programs_manager_v1`, `rpi`, `ros_control`). `status`: `Active→active`, `Obsolete→obsolete`. Tags = `[slug]` + `debug` / `simulation` / `deprecated` when the audience has `debug` / `simulation` / `deprecated_models`. `to_confirm` lists `audience` / `models` when their marker was present (omitted when empty). `rate` kept verbatim unless `N/A`. `example`: kept only when the inventory gives a non-empty string. `schema`: the inventory override (11th element) when present. Description: inventory text, or `descriptions.yaml` text when the inventory one is empty. `node`: `sheet['nodes']` verbatim. `owner`: `sheet['author']`. Write `external_types.yaml` from `gen_api_xlsx.EXTERNAL_SCHEMAS` (sorted keys, literal blocks). The `__main__` block migrates into `docs/interface_contract/components/`, prints the report, then calls `gen_interface_pages.main([])`.

- [ ] **Step 4: Run** tests → PASS.

- [ ] **Step 5: Run the migration**: `python3 tools/scripts/migrate_inventory_to_yaml.py` → report printed, `rows_out == rows_in - websocket rows`, then `python3 tools/scripts/gen_interface_pages.py --check` → exit 0. Note the WARNING lines (unresolved types) for the user.

- [ ] **Step 6: Spot check** `pages/hardware_interface.md` against the spike page (same 5 provides, same 6 uses) and open two other pages (`arm_commander.md`, `modbus.md`: availability `real`).

- [ ] **Step 7: Commit** `feat(interface-contract): migrate the API inventory to the YAML contract`: ONLY `docs/interface_contract/components/`, `docs/interface_contract/external_types.yaml`, `docs/interface_contract/pages/`. The migration script and its test stay uncommitted (they import the uncommitted `gen_api_xlsx.py`).

### Task 4: Maintenance README and CI job

**Files:**
- Create: `docs/interface_contract/README.md`
- Modify: `.gitlab-ci.yml` (new job after `lint`)

- [ ] **Step 1: Write the README** (English, like the code): purpose (single source of truth for the ROS API; future consumers: NS dictionary, runtime check, Sphinx doc); layout; the format (copy the annotated YAML example of the spec, list of enums, `provides` vs `uses` rules); workflow table for add / modify / rename (keep the key) / delete (`deprecated` for one release first) with the command `python3 tools/scripts/gen_interface_pages.py`; what CI checks and the known gap (real-robot-only interfaces are only checked by review); note that `docs/packages/descriptions.yaml` and `.. rosdoc::` are to be replaced by this contract later.

- [ ] **Step 2: Add the CI job**

```yaml
interface_contract:
  stage: test
  needs: []
  dependencies: []
  script:
    - python3 -m pip install --quiet pyyaml jsonschema pytest
    - python3 -m pytest -q tools/scripts/tests/test_gen_interface_pages.py
    - python3 tools/scripts/gen_interface_pages.py --check
```

- [ ] **Step 3: Verify** locally: `python3 -m pytest -q tools/scripts/tests/test_gen_interface_pages.py` → all pass; `python3 tools/scripts/gen_interface_pages.py --check` → 0; `python3 -c "import yaml; yaml.safe_load(open('.gitlab-ci.yml'))"` → no error.

- [ ] **Step 4: Commit** `docs(interface-contract): document the contract workflow and check it in CI`.

### Task 5 (after the user's review, done by the user): cleanup

- [ ] The user deletes the local-only files listed in Global Constraints. Nothing to commit: none of them was ever tracked.
