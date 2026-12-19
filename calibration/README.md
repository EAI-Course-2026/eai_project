# Shared calibration contract — Windows and macOS

`scs215_so101.json` is the single active calibration for the team's physical
SCS215/SO-101 arm. Every collaborator uses the same file and the same pinned
LeRobot 0.6.2 fork (`6a07790`). A port name is not a robot identity.
`local/arm-calibration/` holds the current machine-local bundle, including
sidecars and metadata, for a separately registered arm such as `arm_02`.

| Location | Meaning | Committed? |
| --- | --- | --- |
| `calibration/scs215_so101.json` | Joint IDs, direction, offsets and command ranges in raw encoder counts | Yes |
| `calibration/scs215_so101.meta.json` | Hardware asset label, capture method/date and verification evidence | Yes |
| `calibration/history/` | Superseded snapshots, inactive candidates, paired old poses and write receipts | Yes; never selected by default |
| `calibration/vision/` | Reviewed camera intrinsics and robot-camera hand-eye results, keyed by stable asset IDs | Yes, after review |
| `calibration/workstation/` | Reviewed workstation geometry: surface/mount transforms and profile references; schema in [workstation/README.md](workstation/README.md) | Yes, after review |
| `src/eai_robot/calibration/` | Calibration algorithms, read-only workstation loader and command workflows | Yes; source code |
| `local/arm-calibration/` | Active per-arm calibration bundle for locally calibrated arms such as `arm_02` | No; ignored |
| `local_artifacts/experiments/` | Raw captures, pose samples, solver intermediates and unreviewed candidates | No; ignored |
| `local_artifacts/validation/` | Frozen historical evidence and superseded calibration snapshots | No; ignored |
| `configs/hardware.local.toml` | This computer's serial port and camera index | No; ignored by Git |
| `outputs/` | Machine-specific captures and diagnostic logs | No; ignored by Git |

The metadata `hardware_id` is the team's asset label `scs215_so101`, not a USB
adapter name, serial port or OS-specific LeRobot cache ID. Metadata must not
contain host ports, host usernames or absolute paths. Generic device examples
in setup documentation are examples, not shared runtime values.

## Vision calibration

Follow LeRobot's code/data boundary: calibration workflows are implemented and
versioned with application source; calibration outputs are stored separately,
keyed to stable hardware identities, and loaded by the runtime. For this team,
reviewed shared results live in `calibration/vision/` so collaborators use one
reproducible camera/rig configuration. Raw samples and intermediate results
remain machine-local under `local_artifacts/experiments/` until a result is
reviewed. Do not put executable calibration scripts or raw captures beside the
active shared JSON files.

LeRobot's standard `lerobot-calibrate` entry point dispatches to the selected
robot or teleoperator's `calibrate()` implementation. Its calibration files
normally live in the user cache under a device-type and device-ID path; that
default is useful for per-installation robot data. The team-shared SCS215 file
is an intentional project-level source of truth, so the repo keeps it in Git
instead of silently switching machines to independent caches.

## Limits and verification

EEPROM limits are stored command restrictions. The active JSON matches the
recorded EEPROM readback. Manually observed safe travel is evidence of the
user-selected range, not a measurement of mechanical hard stops. Control may
apply an additional inward margin. The 3-count feedback allowance never expands
command limits. Shared files preserve the fact that powered motion and physical
FK alignment have not yet been verified.

A new computer needs local device configuration, not recalibration of an
unchanged arm. Changed joints, IDs, assembly or EEPROM require a fresh hardware
comparison and, where appropriate, a reviewed recalibration. Connection is
read-only; it does not automatically overwrite EEPROM or copy a stale fork
snapshot into a per-user HF cache.

Daily commands use `uv run --locked`. Before hardware work, synchronize
with `uv sync --locked`; use `--no-sync` only in an already verified environment.
See the [shared command policy](../docs/environments.md#command-policy).

## Kinematic angle mapping (optional sidecar extension)

`<calibration stem>.zero.json` may also hold measured affine maps from raw counts
to URDF joint degrees:

```json
"raw_to_urdf_deg": {
  "elbow_flex": {"slope_deg_per_count": 0.2921, "intercept_deg": -34.2}
}
```

For a joint with an affine map, `angle_deg = slope_deg_per_count * raw + intercept_deg`
overrides the range-endpoint linear assumption and any `zero_offset_deg` on that
joint. Other joints keep the existing zero-offset mapping. The JSON calibration
file remains six joints only.

`scripts/calibration/calibrate_kinematics.py` captures and fits these maps for one arm
(default B / `arm_02`) without torque, motion commands, EEPROM writes or camera
access. The capture records a 20 Hz `trace.jsonl` with all six raw counts, read
latency, periodic torque/status/voltage/temperature/load diagnostics, baseline
noise and per-mark statistics. For each joint, manually move only that joint in
boot-off torque mode, measure its angle in the URDF joint convention, and type
`m <angle_deg>`; repeat at three or more positions spanning at least 30 degrees.
`fit` runs ordinary least squares and writes `fit.json` plus a candidate sidecar;
the active calibration and sidecar are untouched. Review residuals (default
thresholds 0.3 deg RMS / 0.6 deg max) and promote the candidate explicitly.
This calibrates joint angle mapping only; camera intrinsics and top-view or
wrist hand-eye extrinsics remain separate.

## Local setup

Copy `configs/hardware.example.toml` to `configs/hardware.local.toml`. Set
`[serial].port` to the port shown by `python -m serial.tools.list_ports`, and
`[camera].index_or_path` to the integer index verified on that computer. Local
files can contain only the sections being overridden; missing values come from
the portable example.

The commands below assume the local configuration is in place:

```sh
uv sync --locked
uv run --locked eai-robot arm-serial inspect
uv run --locked eai-robot mapping
uv run --locked eai-robot fk --hardware
uv run --locked eai-robot vision --preview
```

Vision refuses to select a camera when no local index or explicit
`--camera-index` is provided. Changing the camera index cannot change arm
calibration. Control and CUDA training environments retain separate locks.
