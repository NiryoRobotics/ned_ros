# ROS interface contract

Single source of truth for the ROS interfaces of the stack (topics, services, actions, parameters).

## Layout

| Path                                                     | Content                                                                                                                                     |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `components/<slug>.yaml`                               | SOURCE, one file per component. Edit these.                                                                                                 |
| `contract.schema.json`                                 | JSON Schema of a component file.                                                                                                            |
| `external_types.yaml`                                  | GENERATED definitions of the types that are not in this repository (std_msgs, geometry_msgs...), committed. Never edit by hand.             |
| `pages/`                                               | GENERATED Markdown (index, one page per component, `types.md`), committed. Never edit by hand.                                            |
| `../../niryo_robot_bringup/config/ros_interfaces.json` | GENERATED dictionary of the `provides` (key -> name, type, models, availability), committed. Served by the robot API. Never edit by hand. |
| `../../niryo_robot_bringup/config/ros_types.json`      | GENERATED catalog of the types of the dictionary (type -> fields), committed. See "Types catalog". Never edit by hand.                      |
| `../../tools/scripts/gen_interface_pages.py`           | Validates the contract and renders `pages/`, the dictionary and the types catalog.                                                        |
| `../../tools/scripts/interface_types.py`               | Module of the generator: parser of the definitions, types catalog, `types.md`.                                                            |
| `../../tools/scripts/update_external_types.py`         | Rewrites `external_types.yaml` from a ROS Noetic installation.                                                                            |

Type definitions are resolved from the `.msg` / `.srv` / `.action` files of this repository, then from
`external_types.yaml`. Do not copy
a schema into the contract: `schema` is only for interfaces with no interface file (parameters...).

## Types catalog

`ros_types.json` gives the fields of every type of the dictionary, so that a consumer (Niryo Studio)
can derive its own types from it. It is generated with the dictionary, checked by the same CI job and
installed with it (`niryo_robot_bringup` installs its whole `config/` directory). `pages/types.md` is
the same content for a reader, and each entry of a component page links its type to it.

From the dictionary to the catalog: the `type` of an entry of the `topics`, `services` and `actions`
sections of `ros_interfaces.json` is a key of `types` in `ros_types.json`. For an action it is
`<package>/<Name>Action`, the type an action client takes.

```json
{
  "primitives": { "int32": "JSON number (integer)", "...": "..." },
  "types": {
    "niryo_robot_msgs/HardwareStatus": {
      "kind": "message",
      "source": "niryo_robot_msgs/msg/HardwareStatus.msg",
      "fields": [
        {"name": "header", "type": "std_msgs/Header"},
        {"name": "motor_names", "type": "string", "array": true},
        {"name": "covariance", "type": "float64", "array": true, "length": 9},
        {"name": "rpi_temperature", "type": "int32", "doc": "comment of the line"}
      ],
      "constants": [{"name": "NORMAL", "type": "int8", "value": 0}]
    },
    "niryo_robot_msgs/SetBool": {"kind": "service", "source": "...", "request": {"fields": []}, "response": {"fields": []}},
    "niryo_robot_arm_commander/RobotMoveAction": {"kind": "action", "source": "...", "goal": {"fields": []}, "result": {"fields": []}, "feedback": {"fields": []}}
  }
}
```

- Scope: the types of the `provides` of kind topic, service and action, and every message type they
  nest, recursively. Nothing for the parameters and the `uses`. An entry with a `schema` field or a
  wildcard type (`/rosapi/*`, `/tf2_web_republisher`) is not in the catalog: its `type` in the
  dictionary has no key in `types`.
- One entry per name: a message and a service of the same name, or a message named as an action key
  (`<Name>Action`), cannot both be in the catalog; the generator fails.
- Actions: the entry `<package>/<Name>Action` describes the goal, the result and the feedback, which
  is what an action client (roslibjs `ActionClient`) sends and receives. On the raw actionlib topics
  (`<action>/goal`, `/result`, `/feedback`) they are wrapped in `<Name>ActionGoal` {`header`,
  `goal_id`, `goal`}, `<Name>ActionResult` {`header`, `status`, `result`} and `<Name>ActionFeedback`
  {`header`, `status`, `feedback`}; these wrappers are not in the catalog.
- `kind` is `message`, `service` or `action`. A message has `fields`; a service has `request` and
  `response`, an action `goal`, `result` and `feedback`, each with its own `fields`.
- `fields` are in the order of the definition. `type` is a key of `primitives` or a key of `types`
  (always `<package>/<Name>`; `Header` is `std_msgs/Header`). `array: true` for `[]` and `[N]`,
  `length` only for a fixed size. Keys with no value are left out.
- `constants` (left out when there is none) are next to the `fields` of their block; `value` is a
  number, a boolean or a string.
- `doc` is the comment written on the SAME line as the field or the constant, nothing else: a comment
  on its own line is taken as the title of a group of fields and is ignored. To document a field for
  the consumers, write the comment at the end of its line in the `.msg` / `.srv` / `.action` file.
- `source` is the path of the definition file in this repository, or `external` for a type of another
  package (definition in `external_types.yaml`).
- `primitives` says how rosbridge (rosbridge_library, Noetic) writes each ROS primitive in JSON, with
  its default settings (base64 is its default JSON encoding of the binary arrays). The `uint8[]` /
  `char[]` rule applies to a field written `{"type": "uint8", "array": true}` (or `char`) in the
  catalog, with or without `length`:

| Primitive                                                    | JSON encoding                                                                                                                                                       |
| ------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `bool`                                                     | boolean                                                                                                                                                             |
| `int8`, `uint8`, `int16`, `uint16`, `int32`, `uint32`      | number (integer)                                                                                                                                                    |
| `int64`, `uint64`                                          | number (integer); not exact above 2^53 in JavaScript                                                                                                                |
| `float32`, `float64`                                       | number; NaN and infinity are sent as `null`                                                                                                                       |
| `string`                                                   | string                                                                                                                                                              |
| `time`, `duration`                                         | object `{"secs": integer, "nsecs": integer}`                                                                                                                      |
| `char`, `byte`                                             | number (integer); deprecated aliases of `uint8` and `int8`                                                                                                      |
| `uint8[]`, `char[]` (a field with `array: true`)           | base64 string in the messages sent by rosbridge, fixed-size arrays included; in the messages it receives, rosbridge takes a base64 string or an array of numbers |

The generator fails (exit 2) when the definition of a type of the catalog, or of a type it nests, is
not found: the message names the type and the interfaces or types that reference it.

The types of the `uses` (topic, service, action; same exceptions: `schema`, wildcard type) are not in
the catalog, but each must have a definition too, in this repository or in `external_types.yaml`:
this catches a wrong type name. Only the type itself is looked up, not the types it nests.

## Format

```yaml
component: Hardware interface
node: /niryo_robot_hardware_interface
status: active                  # active | obsolete
description: >-
  ...
provides:                       # the API of this component
  - key: hardwareStatus         # one camelCase word, unique in the whole stack, stable across renames
    tags: [hardware_interface, monitoring]
    name: /niryo_robot_hardware_interface/hardware_status
    kind: topic
    role: publish
    type: niryo_robot_msgs/HardwareStatus
    rate: 2 Hz                  # optional, free text
    latched: false              # optional (topics)
    queue_size: 10              # optional (topics)
    qos_note: ...               # optional: queue / latch text that is not a plain number
    schema: |                   # optional: ONLY when no .msg/.srv/.action exists
      ...
    example: rosservice call ...   # optional
    models: [all]
    audience: [clients, modbus]
    availability: [real, sim]
    to_confirm: [availability]  # optional
    deprecated: "5.9.0, replaced by <key>"   # optional
    description: >-             # 40 words at most, see "Writing a description"
      ...
    details: >-                 # optional: facts a consumer needs that do not fit in the description
      ...
uses:                           # interfaces of other components this one depends on (not exported)
  - name: /niryo_robot_status/robot_status
    kind: topic
    role: subscribe
    type: niryo_robot_status/RobotStatus
    models: [ned, ned2, ned3_pro]
    audience: [internal]
    description: >-
      ...
    details: >-                 # optional
      ...
```

All top-level fields and all fields shown without "optional" are required (a `uses` entry has no
`key`, `tags` or `availability`). Unknown fields are rejected.

| Field            | Allowed values                                                                                                                                                    |
| ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `status`       | `active`, `obsolete`                                                                                                                                          |
| `kind`         | `topic`, `service`, `action`, `parameter`                                                                                                                 |
| `role`         | topic: `publish` / `subscribe`; service, action: `server` / `client`; parameter: `read` / `read_write`                                                |
| `models`       | `all`, `niryo_one`, `ned`, `ned2`, `ned3_pro`                                                                                                           |
| `audience`     | `clients`, `system_software`, `modbus`, `internal`, `debug`, `simulation`, `deprecated_models`                                                      |
| `availability` | `real`, `sim` (where the interface exists: on the real robot, in simulation, or both)                                                                         |
| `to_confirm`   | `audience`, `models`, `availability`: fields not yet proven by the code. Rendered as a warning badge; resolve it when you verify the field, then remove it. |
| `description`  | 1-2 sentences, 40 words at most (checked on every component, `provides` and `uses` entry). See "Writing a description".                                       |
| `details`      | Optional text placed right after `description`, rendered collapsed under the entry.                                                                             |
| `key`          | `^[a-z][a-zA-Z0-9]*$`: one camelCase word, e.g. `hardwareStatus`. See below.                                                                                  |

### Choosing a `key`

The key is the word consumers (Niryo Studio) use to address the interface. It says, in this order,
the FEATURE, the element, and the NATURE of the interface. It is clear when read alone (`enableJog`,
not `enable`; `armTcpPoseStatus`, not `poseStatus`). No dots, no underscores, no `niryoRobot` prefix,
no package name unless it is the feature word (`ledRing`, `conveyor`, `vision`, `sound`). Unique in
the whole stack, whatever the case (the anchors of the pages are the lower-cased keys).

The nature is a closed vocabulary, checked by the generator:

| Nature of the interface                                                                                                | Form                                       | Examples                                                                             |
| ---------------------------------------------------------------------------------------------------------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------ |
| Topic published: current state (periodic, latched or republished on change)                                            | noun phrase + `Status`                   | `hardwareStatus`, `jogEnabledStatus`, `conveyorStatus`, `learningModeStatus` |
| Topic published: one-shot event (only when something happens)                                                          | noun phrase + `Event`                    | `collisionDetectedEvent`, `trajectoryRecordedEvent`, `stackHeartbeatEvent`     |
| Topic published: list                                                                                                  | noun phrase + `List`                     | `savedPoseList`, `programList`                                                   |
| Topic published: image, video or continuous data flow (camera, tf, joint states, logs, markers)                        | noun phrase + `Stream`                   | `cameraVideoStream`, `jointStatesStream`, `tfTransformsStream`                 |
| Topic the stack subscribes to, carrying a command written by a client; or topic published as a command to another node | noun phrase + `Command`, no leading verb | `jogPoseCommand`, `niryoStudioHeartbeatCommand`, `trajectoryControllerCommand` |
| Topic the stack subscribes to, carrying a flow (image, video)                                                          | noun phrase + `Stream`                   | `clientVideoStream`, `gazeboCameraStream`                                        |
| Topic the stack subscribes to, carrying a state                                                                        | noun phrase + `Status`                   | `hardwareCollisionStatus`, `motorDebugActiveStatus`                              |
| Service, action (one key per action: goal, feedback and result derive from it)                                         | verb + feature, none of the suffixes above | `moveArm`, `enableJog`, `listSavedPoses`, `setLedRingAnimation`              |
| Parameter                                                                                                              | noun phrase + `Param`                    | `modbusServerPortParam`, `cpuTemperatureWarnThresholdParam`                      |

- A subscribed topic ends with `Command`, `Stream` or `Status`; `Event` and `List` are reserved to
  published topics.
- `State` is never used as a suffix, whatever the kind (topic, service, action, parameter): a state
  topic ends with `Status`, a service is named after what it does (`setBaseLedColor`).
- Name the nature of the interface, never a field of its message. What NOT to do: the topic
  `free_drive_button_status` was once keyed `freeDriveButtonAction` because its message has an
  `action` field; the topic is the status of the button, so the key is `freeDriveButtonStatus`.
- `Status` or `Event`: read how the topic is published. Periodic, latched or "true while..." is a
  `Status`; published once when something happens (trigger, `std_msgs/Empty`, error message) is an
  `Event`.
- Same verb for the same operation everywhere: `get` / `set`, `enable` (true / false), `start` /
  `stop`, `list` (service returning a list), `manage` (one service with
  several commands: save, delete...).
- A topic and a service sharing a ROS name differ by form: `armCommandActiveStatus` (topic),
  `isArmCommandActive` (service).
- Variants are told apart by a meaningful word, never by a number: `ttlConveyorIdPoolParam` /
  `canConveyorIdPoolParam`, `executeProgram` / `executeLegacyProgram` (programs manager v1).
- Low-level and debug interfaces carry their scope, so they cannot be taken for user features:
  `readTtlRegister`, `openGripperMotor`, `startMotorsReport`, `visionDebugMarkersStream`.

### Writing a description

`description` says what the interface does or represents for its consumer, in 1-2 sentences and 40
words at most, with the units when relevant. The same limit is checked on the description of a
component. Durations, limits and default values a client relies on (a timeout it must respect, the
default of a parameter) are facts for the consumer: keep them.

Leave out:

- a. values copied from the message definition (enum constants such as `SAVE=1, DELETE=-1`): the
  entry links to its type in `pages/types.md`;
- b. caller lists ("Used by...", "Called by...", "Not called by any node"): `audience` and the `uses`
  of the other components carry them. Keep a short "never published" / "dead" fact when it tells the
  consumer that the interface is unusable;
- c. internal configuration values that will rot (tolerances, retry counts, internal timeouts, rates
  already in `rate`). `rate` holds the value only (`10 Hz`), not the config file or parameter name;
- d. implementation details (file paths, class or function names, internal mechanics).

`details` holds what a consumer needs and that does not fit in 40 words: preconditions and rejection
conditions, error or status codes returned and when, differences between robot models, side effects,
meaning of fields the definition does not make obvious. No a-d content there either. Do not add
`details` when the description is enough.

Before:

```yaml
    description: >-
      Calibrate the steppers. value: 1 = auto calibration, 2 = manual (Niryo One only; accepted as a
      no-op SUCCESS on the other robots). On Niryo One / Ned the learning mode is activated first.
      The control loop is paused during the calibration and the controller is reset after a success.
      Status CALIBRATION_NOT_DONE / FAILURE on error. Used by ros_wrapper.calibrate_auto /
      calibrate_manual (Modbus) and the rpi button.
```

After:

```yaml
    description: >-
      Calibrate the steppers: value 1 = auto calibration, 2 = manual (Niryo One only; accepted as a
      no-op SUCCESS on the other robots).
    details: >-
      On Niryo One / Ned the learning mode is activated first. The control loop is paused during the
      calibration and the controller is reset after a success. Status CALIBRATION_NOT_DONE or
      FAILURE on error.
```

### `provides` or `uses`

| Put in `provides`                                                                                 | Put in `uses`                                                                                                                              |
| --------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| Topics the component publishes                                                                      | Topics it subscribes to, when another component publishes them                                                                               |
| Services and actions it serves                                                                      | Services and actions it calls (clients)                                                                                                      |
| Parameters under the namespace of one of its nodes                                                  | Parameters of other components                                                                                                               |
| Topics it subscribes to when nobody in the stack publishes them (command topics written by clients) | actionlib sub-topics (`/goal`, `/result`, `/feedback`, `/status`, `/cancel`) of another component's action, whoever publishes them |

A (ROS name, kind) pair is in at most one `provides` of the whole stack (a topic and a service may
share a name). If several components expose the same name, one keeps it in `provides` and the others
list it in `uses`.

## Workflow

After any change run `python3 tools/scripts/gen_interface_pages.py`, then commit the YAML, the
regenerated `pages/`, the dictionary and the types catalog together. Needs PyYAML and jsonschema. After a change to the
generator itself, also run `python3 -m pytest -q tools/scripts/tests`.

| Change                           | What to do                                                                                                                                                                                                              |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Add                              | Add an entry to `provides` (or `uses`) of the component file with a new unique `key` (see "Choosing a `key`"). Pick `availability` and `models` from the launch files; if unsure, say so in `to_confirm`. |
| Modify                           | Edit the entry in place. Keep the `key`.                                                                                                                                                                              |
| Rename (topic, service, type...) | Change `name` / `type` only. Keep the `key`: consumers such as NS identify the interface by its key, so it stays unaffected.                                                                                      |
| Delete                           | First mark it `deprecated: "<version>, replaced by <key>"` and keep it for one release. Remove the entry in the following release.                                                                                    |
| Edit a `.msg` / `.srv` / `.action` file of an interface of the contract | Rerun the generator and commit `ros_types.json` and `pages/types.md` with the file: the CI fails otherwise.                                                                  |
| Use a new type of another package (in a `provides`, a `uses`, or nested in one of our types) | Run `update_external_types.py` (below), then the generator. Commit `external_types.yaml` with the rest.                                                            |

`external_types.yaml` holds the definitions, comments included, of the types of other packages that the
contract needs, and nothing else:

- for the `provides`: the type and every type it nests, recursively (the catalog needs all of them);
- for the `uses`: the type alone, to check that it exists (the types it nests are not written: the
  closure of the moveit types alone would be several times the rest of the file).

It is rewritten from a ROS Noetic installation, here the one of the development image (the generator
itself never reads `/opt/ros`):

```bash
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD":/repo -w /repo --entrypoint python3 \
  registry.gitlab.tools.niryo.com/robot/ned/development-tools/development-tools:latest \
  tools/scripts/update_external_types.py
```

The key of a type is `<package>/<Name>`, the name of its file: an action is under its base name
(`control_msgs/FollowJointTrajectory`, not `...Action`).

## Commands

| Command                                                  | Effect                                                                                                                   |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------ |
| `python3 tools/scripts/gen_interface_pages.py`         | Validate, then regenerate `pages/`, the dictionary and the types catalog. Exit 2 on a validation error.                                   |
| `python3 tools/scripts/gen_interface_pages.py --check` | Validate and fail (exit 1) if `pages/`, the dictionary or the types catalog is out of date; writes nothing. Exit 2 on a validation error. |
| `python3 tools/scripts/update_external_types.py`       | Inside a ROS environment: rewrite `external_types.yaml`. Exit 2 when a type is not in the ROS installation either.                        |

Options `--contract-dir`, `--workspace`, `--dictionary` and `--types-catalog` change the contract directory,
the workspace searched for `.msg` / `.srv` / `.action` files, the dictionary path and the catalog path. A type
of the catalog, or of a `uses`, that cannot be resolved is a validation error.

## CI

Job `interface_contract` (stage `test`, no ROS build) runs the generator tests, then `--check`. It
fails when a component file does not match the schema (key format included), when a `key` does not
follow the nature vocabulary, when a description exceeds 40 words, when a `key` or a (name, kind) pair in
`provides` is duplicated, when the definition of a type of the catalog or of a `uses` is missing, or when `pages/`, the
dictionary or the types catalog (`ros_types.json`, `pages/types.md`) was not regenerated.

Known gaps:

- The runtime conformance check (stack in simulation compared to the `provides` whose `availability`
  contains `sim`) is planned, not in place. Today nothing proves that the YAML matches the running stack.
- Interfaces that exist only on the real robot (`availability: [real]`) can never be checked that
  way: only merge request review covers them.
