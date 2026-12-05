# Exporting a calibrated Flexiv robot MJCF

**You do not need this tool to run the Flexiv-MuJoCo Bridge App.** The app calibrates every robot itself once it connects, without writing any files; see [Robot calibration](../../README.md#robot-calibration) in the main README.

Use this tool when you want an MJCF file that carries one robot's per-unit kinematic calibration, to use outside the bridge app, e.g. in your own MuJoCo scenes. It pulls the robot's calibration through RDK, the same way the bridge app does, and saves it into a per-robot copy of the robot's MJCF.

## Requirements

The environment `setup_ws.sh` creates, `.venv/`, has everything the tool needs: MuJoCo, `flexivrdk` and PyYAML. Use the `flexivrdk` that matches the robot's software, e.g. 1.9.4.1 for Elements Studio v3.11.4.

RDK must be able to reach the robot: Remote Mode (*Ethernet*) must be on in Elements Studio, and for a simulated robot, it must be connected to the bridge app.

The nominal kinematics template that RDK fills in is the robot's `kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout the source MJCF comes from (`assets/` by default).

## Usage

From the root of this repo, pass the robot's serial number. The source MJCF is the bundled one for that model in `assets/mjcf/`:

```
.venv/bin/python tools/calibration/export_calibrated_mjcf.py --robot-sn "Rizon 4-000001"
```

Pass `--mjcf <path>` to calibrate a specific MJCF instead of the bundled one, and `--kinematics <yaml>` to apply a calibrated kinematics YAML, e.g. one the tool wrote before, instead of pulling one through RDK. For all options, run `.venv/bin/python tools/calibration/export_calibrated_mjcf.py --help`.

### Output

The source MJCF is not modified. The tool writes a copy named after the robot as the bridge app names it in MuJoCo (the serial number without spaces, and `_` for `-`) into `calibrated/` (or `--out-dir`), which git ignores:

```
assets/mjcf/flexiv_rizon_4/        <- source (unchanged; keeps the meshes)
calibrated/Rizon4_000001/          <- calibrated copy
  Rizon4_000001.xml                   (the calibrated MJCF)
  Rizon4_000001_kinematics.yaml       (the values that were applied)
  scene.xml                           (the source's scene, around the calibrated MJCF)
calibrated/Rizon4_000001_synced_kinematics.yaml   (what RDK returned)
```

The meshes are shared through a relative path, not copied, so keep the copy where it is relative to the source. If the source changes, re-run to regenerate. Open `scene.xml` in MuJoCo's viewer (`.venv/bin/python -m mujoco.viewer --mjcf calibrated/Rizon4_000001/scene.xml`) to look at it.

You can also point a bridge app config's `mjcf:` at the calibrated copy. The app still pulls and applies the robot's calibration once it connects, which gives the same result.

## Supported models

Every model Flexiv Sim Assets has a kinematics template for: the 7-DoF Rizon series (Rizon 4, 4s, 4M, 4R, 10, 10s, 10R), the Enlight L, the dual-arm Enlight LL, and the MICO Core, Plus, Ultra D and Ultra O. The bridge app supports the same models.

### Enlight LL and MICO

Where the two arms are mounted is part of these robots' calibration (their arm adapters), not of the model. The bundled `enlight_ll` MJCF mounts both arms at the origin, so they overlap until it is calibrated. Calibrating places the arms where the robot has them, as well as applying each arm's own kinematic calibration.

`SyncKinematicsYAML` fills in only the entries the template lists. The Flexiv Sim Assets templates of these robots list the arm adapters in their `EXT_AXIS` section, so RDK fills them in along with `ARM_1` (the left arm) and `ARM_2` (the right arm). An arm adapter goes into the arm's `base_link` body where the MJCF has one, and into its `link1` body where it does not, like the MICO's.

## How it works

The calibration code is shared with the bridge app, in the `flexiv_mujoco` package at the root of this repo:

- `flexiv_mujoco/kinematics_sync.py` pulls the calibrated kinematics through RDK.
- `flexiv_mujoco/calibration.py` writes them into the MJCF's body poses. The bridge app writes them into the compiled model of one robot, and this tool saves them into the per-robot copy.

`tests/test_calibration.py` checks both against the expected flange poses of the calibration fixtures of Flexiv Sim Assets, and that applying each model's nominal template leaves its MJCF as it is.
