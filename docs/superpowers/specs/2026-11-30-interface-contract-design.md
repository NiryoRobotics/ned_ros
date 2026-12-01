# Interface contract of the ROS stack: design

Date: 2026-11-30 · Author: Thomas Degallaix · Status: approved

## Intent

Have ONE source of truth for the ROS interfaces of the stack (topics, services, actions, parameters):
readable by a human, usable by code, non-proprietary, maintained by hand next to the code. It replaces
the generated `docs/specs/Ned stack API.xlsx` (Excel = proprietary, inventory locked in a 4148-line
Python script). Later it will feed the Niryo Studio (NS) dictionary, a runtime conformance check in CI,
and the public Sphinx documentation.

## Goals (this batch)

- One YAML file per component in `docs/interface_contract/components/`, created ONCE by migrating the
  inventory of `tools/scripts/gen_api_xlsx.py` (+ descriptions of `docs/packages/descriptions.yaml`
  when the inventory has none), then maintained by hand.
- A permanent generator that validates the contract and renders internal Markdown pages (one per
  component + an index), committed so they are readable in GitLab.
- A maintenance README (how to add / modify / rename / delete an interface).
- CI jobs: contract valid, pages up to date.

## Non-goals (later batches)

- NS dictionary (`ns_interfaces.json`).
- Runtime conformance check (stack in simulation vs `provides` whose `availability` contains `sim`).
- Sphinx directive replacing `.. rosdoc::` and `descriptions.yaml` (public doc, audience filter).
- Non-ROS APIs: PyNiryo TCP protocol, Modbus registers (later, own format); system-software HTTP /
  Socket.IO (belongs to the system-software repo).

## Anti-goals

- An interface silently lost by the migration.
- A contract that needs the stack running to be read or rendered.
- Schemas copied by hand into the contract (they are resolved from `.msg` / `.srv` / `.action`).
- Touching the public GitLab Pages documentation in this batch.

## Approaches considered

| Approach | Trade-off | Decision |
|---|---|---|
| YAML per component + JSON Schema | readable, comments, lists, clean diffs; needs a rendered view | **chosen** |
| CSV / TSV | spreadsheet-friendly; bad at lists, long text, comments, diffs | rejected |
| AsyncAPI | standard; maps ROS services / actions badly, heavy | rejected |
| Pages fed into the Sphinx doc now | single doc; public doc constraints slow this batch | later batch |

Schemas: resolved statically from the type (works for interfaces absent in simulation). The runtime
scan is only a guard that the spec was updated.

## Format (decided)

```yaml
component: Hardware interface
node: /niryo_robot_hardware_interface
status: active                  # active | obsolete
description: >
  ...
provides:                       # the API of this component (exported to NS later)
  - key: hardwareStatus         # one camelCase word, unique in the whole stack, stable across renames
    tags: [hardware_interface, monitoring]
    name: /niryo_robot_hardware_interface/hardware_status
    kind: topic                 # topic | service | action | parameter
    role: publish               # topic: publish | subscribe; service/action: server; parameter: read | read_write
    type: niryo_robot_msgs/HardwareStatus
    rate: 2 Hz                  # optional, free text
    latched: false              # optional (topics)
    queue_size: 10              # optional (topics)
    qos_note: ...               # optional: queue / latch text the migration could not parse
    schema: |                   # optional: ONLY when no .msg/.srv/.action exists (parameters...)
      ...
    example: rosservice call ...                # optional
    models: [all]               # all | niryo_one | ned | ned2 | ned3_pro
    audience: [clients, modbus] # clients | system_software | modbus | internal | debug | simulation | deprecated_models
    availability: [real, sim]   # real | sim
    to_confirm: [availability]  # optional: fields not proven by the code
    deprecated: "5.9.0, replaced by <key>"   # optional
    description: >              # for the consumer, 1-2 sentences, 40 words at most (checked)
      ...
    details: >                  # optional: preconditions, error codes, per-model behaviour, side effects
      ...
uses:                           # interfaces of other components this one depends on (not exported)
  - name: ...
    kind: ...                   # same fields (details included), no key / tags / availability
```

- `provides` holds: topics published, services / actions served, parameters under the namespace of
  one of the component's nodes, and topics SUBSCRIBED by the component when nobody in the stack
  publishes them (command topics written by clients), except actionlib sub-topics (`/goal`,
  `/result`, `/feedback`, `/status`, `/cancel`). Clients, action clients and everything else: `uses`.
- Topics published for another component's action (actionlib `<action>/cancel`, `/goal`...) are `uses`.
- A (ROS name, kind) pair appears in at most one `provides` of the whole stack (a topic and a service may share a name, e.g. `/niryo_robot_arm_commander/is_active`). When the inventory has several
  providers (e.g. the end effector GUI republishes the button topics), the first sheet in inventory
  order keeps it in `provides`, the others get it in `uses`; the migration lists these cases.
- Type definitions are resolved from the `.msg` / `.srv` / `.action` files of THIS repository, then
  from `docs/interface_contract/external_types.yaml` (std_msgs, actionlib..., copied once from the
  EXTERNAL_SCHEMAS of gen_api_xlsx.py). Never from /opt/ros: the rendered pages must be identical on
  every machine, otherwise the "pages up to date" CI check flakes.

## Key rule

Decided after the migration (the mechanical `<component_slug>.<last segment>` keys were rejected): a
key is ONE camelCase word, regex `^[a-z][a-zA-Z0-9]*$`, no dots, no underscores, unique in the whole
stack (case-insensitively: the page anchors are the lower-cased keys). It says feature + element +
NATURE and is clear when read alone (`enableJog`, not `enable`). The keys are the vocabulary Niryo
Studio will use to address the robot API.

Nature, closed vocabulary enforced by the generator:

- Topic published, current state (periodic / latched): suffix `Status` (`jogEnabledStatus`). `State`
  is banned as a suffix.
- Topic published, one-shot event: suffix `Event` (`collisionDetectedEvent`).
- Topic published, list: suffix `List` (`savedPoseList`).
- Topic published, image / video / continuous data flow: suffix `Stream` (`cameraVideoStream`).
- Topic subscribed by the stack: `Command` when a client writes a command (noun phrase, no leading
  verb: `jogPoseCommand`), `Stream` when it carries a flow (`clientVideoStream`,
  `gazeboCameraStream`), `Status` when it carries a state (`hardwareCollisionStatus`,
  `motorDebugActiveStatus`). `Event` and `List` are reserved to published topics.
- Topic published as a command to another node: suffix `Command` (`trajectoryControllerCommand`).
- Service / action: verb + feature, none of these suffixes (`moveArm`, `listSavedPoses`). One key
  per action.
- Parameter: noun phrase + `Param` (`modbusServerPortParam`).

Other rules:

- The nature is that of the interface, never a field of its message (`freeDriveButtonStatus`, not
  `freeDriveButtonAction`).
- A topic and a service sharing a ROS name differ by form (`armCommandActiveStatus` /
  `isArmCommandActive`).
- Variants are told apart by a meaningful word (TTL / CAN, `Legacy` for the programs manager v1),
  never by a number suffix.
- Low-level / debug interfaces carry their scope (`readTtlRegister`, `startMotorsReport`).
- No `niryoRobot` prefix, no package name unless it is the feature word (ledRing, conveyor, vision,
  sound).
- A key never changes when the ROS name or type is renamed: consumers identify the interface by it.

## Validation rules (generator)

JSON Schema (`docs/interface_contract/contract.schema.json`) + cross-file rules: keys unique (case-insensitively), key nature suffix matching the kind / role, component and entry descriptions of 40 words at most, ROS name
unique across `provides`, `uses` entries resolvable or flagged (warning only).

## Initial values set by the migration (reviewed by hand afterwards)

- key = `<component_slug>.<last segment of the name>`; on collision, more segments are used; any
  remaining collision stops the migration. SUPERSEDED after the migration: the keys were renamed by
  hand, see "Key rule" above.
- tags = component slug + `debug` / `simulation` / `deprecated` derived from the audience.
- availability: `[real]` for the Modbus component (modbus_server.launch is `unless simulation_mode`)
  and for `/niryo_robot/info/*` parameters; `[sim]` when the audience is Simulation; `[real, sim]`
  otherwise (no `to_confirm` noise: the later runtime check reveals wrong `sim` entries, and every
  other node is launched in simulation through niryo_robot.launch).
- Sheets excluded: `User interface TCP`, `Modbus registers`; rows of kind WebSocket are skipped
  (listed by the migration).
- "(to confirm)" markers of the inventory → `to_confirm: [...]`.
- description: inventory first, else `descriptions.yaml`.

## Layout

```
docs/interface_contract/
├── README.md                    hand-written: workflow, format, CI
├── contract.schema.json
├── external_types.yaml          definitions of types outside this repo
├── components/<slug>.yaml       SOURCE
└── pages/index.md, <slug>.md    GENERATED, committed
tools/scripts/
├── migrate_inventory_to_yaml.py one-shot, deleted after the review
└── gen_interface_pages.py       permanent: validate + render (--check for CI)
```

## CI

New job `interface_contract` (stage `test`, Python + PyYAML + jsonschema, no ROS build needed):
`python3 tools/scripts/gen_interface_pages.py --check` = validate, render to a temp dir, fail if it
differs from `pages/`.

## Left to the builder

Python 3.8 compatible (CI image = ROS Noetic). Exact page layout (follow the spike in `docs/specs/interface_contract_spike/`), slug names, warning
wording, how nested types are linked.

## After the review (end of the batch)

Delete `docs/specs/Ned stack API.xlsx`, `tools/scripts/gen_api_xlsx.py`, the migration script and the
spike directory.
