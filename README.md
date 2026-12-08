# Flexiv MuJoCo

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)

Flexiv MuJoCo connects **MuJoCo** to **Flexiv Elements Studio** through [Flexiv Sim Plugin](https://github.com/flexivrobotics/flexiv_sim_plugin), so simulated Flexiv robots are driven by the same force-torque controller as real ones, and programmed with Flexiv RDK. It also shows how to use the Flexiv Sim Plugin API alongside the MuJoCo Python API.

It is the MuJoCo counterpart of [Flexiv Isaac Sim](https://github.com/flexivrobotics/isaac_sim_ws), with the same bridge app, examples and tools, and the same version numbers: a release works with the same Elements Studio, Flexiv Sim Plugin and Flexiv RDK as the Flexiv Isaac Sim release of the same major and minor version. MuJoCo runs on the CPU, needs no NVIDIA GPU, and installs with `pip`.

```
RDK program
   │ RDK API
   ▼
Elements Studio      simulated controller, RDK server
   │ Sim Plugin API
   ▼
Flexiv MuJoCo        this repo: the bridge app
   │ MuJoCo API
   ▼
MuJoCo               physics
```

## Compatibility

| **OS**                | **Platform** | **MuJoCo** | **Python interpreter** |
| --------------------- | ------------ | ---------- | ---------------------- |
| Linux (Ubuntu 22.04+) | x86_64       | v4.1+      | 3.12 or 3.14           |

Pick the release for your Elements Studio:

| **Elements Studio** | **Robots**                                              | **Flexiv MuJoCo**     |
| ------------------- | ------------------------------------------------------- | --------------------- |
| v3E.2               | Enlight L, Enlight LL, MICO Core, MICO Plus, MICO Ultra | this `v2.x` branch    |
| v3E.1               | Enlight L                                               | `git checkout v2.1.0` |
| v3.11.x             | Rizon and AICO series                                   | the `v1.x` branch     |

The COMPATIBILITY section of each [release's notes](https://github.com/flexivrobotics/flexiv_sim_mujoco/releases) lists the Elements Studio, Flexiv Sim Plugin, Flexiv RDK and Flexiv Sim Assets versions it works with; v2.2.0 uses Flexiv Sim Plugin 2.2, Flexiv RDK 2.2 and Flexiv Sim Assets v1.0.0. The [Flexiv SDK compatibility](https://flexivrobotics.github.io/flexiv_sdk_compatibility/) page lists them for every plugin and RDK release.

## Prerequisites

Install Flexiv Elements Studio v3E.2 and create a simulated robot, following [Flexiv Elements Studio Setup](https://github.com/flexivrobotics/flexiv_sim_plugin/blob/v2.2.0/docs/elements_studio_setup.md). Elements Studio runs on Ubuntu 22.04 only; on a newer Ubuntu, run it in a container.

### Run Elements Studio in a container

`launch_elements_studio.sh` runs an unchanged Elements Studio release package in an Ubuntu 22.04 container. It needs Docker Engine and a local display.

1. Extract the package, e.g. to `~/FlexivElementsStudio`. Don't run its `setup_FlexivElements.sh`; the image already has what it installs.
2. Select the external physics engine, once per package: run `cd ~/FlexivElementsStudio && bash switch_physics_engine.sh`, and pick *External*.
3. From this repo, run `bash launch_elements_studio.sh ~/FlexivElementsStudio`. The first launch builds the image, in a few minutes.

The simulated robots you create persist in the package folder. The container shares this computer's network, so only one Elements Studio runs per computer. Run `bash launch_elements_studio.sh -h` for its other options, such as a shell.

## Setup

The setup creates a Python environment in `.venv/`, with MuJoCo, `flexivsimplugin` and `flexivrdk`. Everything else runs from this repo. Clone it with its submodule, the robot models, and run the setup:

    git clone --recurse-submodules https://github.com/flexivrobotics/flexiv_sim_mujoco.git
    cd flexiv_sim_mujoco && bash setup_ws.sh

It needs Python 3.12 or 3.14 with its `venv` module (on Ubuntu, `python3.12-venv` or `python3.14-venv`), and uses `python3` unless you pass `--python`. In a clone without the submodule, it fetches it.

The commands below run from the root of this repo, with the environment's Python, `.venv/bin/python`.

The setup installs the newest 2.2.x `flexivsimplugin`, 2.2.1 or later, and `flexivrdk`, for Elements Studio v3E.2, so re-running it picks up their bug fixes. Pin a version with `--plugin-version` or `--rdk-version`, and add `--rdk-test-pypi` for an RDK release candidate; run `bash setup_ws.sh -h` for all options.

## Quick start

1. **Check the setup.** Run the follow-target example, which needs no Elements Studio:

       .venv/bin/python examples/follow_target.py

   Double-click the blue `TargetCube` in the viewer, then drag it with *Ctrl* and the right mouse button: the flange follows it, pointing down, wherever it can reach. Without a display, add `--headless`: it moves the cube to three positions and reports how far the flange settles from each.
2. **Configure the robot.** Set the serial number of your simulated robot in `examples/single_arm_app_config.yaml`. Optionally, before starting the bridge app, toggle on *Connect* in Elements Studio and check that MuJoCo reaches the robot: `.venv/bin/python tools/check_sim_plugin_connection.py "Enlight L-123456"`.
3. **Start the bridge app.** It opens the MuJoCo viewer and runs the physics at 2 kHz in real time; add `--headless` to run without it, and `--duration <seconds>` to stop after a while:

       .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/single_arm_app_config.yaml

4. **Connect Elements Studio.** In *Settings* → *Remote Mode*, enable Remote Mode with *Ethernet*, which [calibration](#robot-calibration) needs, then toggle on *Connect*, or off and on again if it is still on from the check. The robot appears at its home pose with no error, and the app logs `Calibrated robot [...]`.
5. **Move the robot.** Swing every joint through RDK, and watch the robot in MuJoCo follow:

       .venv/bin/python tools/rdk/joint_swing.py "Enlight L-123456" --amplitude 6 --cycles 3

   [tools/rdk/contact_force_check.py](tools/rdk/contact_force_check.py) presses the flange of a robot without a tool onto the ground, or onto a surface at the height `--surface-z` gives, and checks the contact force Elements Studio measures.

To restart, start the bridge app before the robot. To restart only the bridge app, close it, toggle off *Connect* in Elements Studio (under *CHANGE CONNECTION*), start the app, and toggle *Connect* back on. You can also restart the app with the robot left connected: the robot syncs with it, but may raise soft errors to clear in Elements Studio.

## Robot calibration

Each robot unit has its own calibrated kinematics, e.g. where an Enlight LL's arms are mounted, while the MJCFs carry the model's nominal ones. A robot connects with the nominal kinematics first, as its RDK server is only reachable once connected. Then the app pulls its calibration through [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), and writes it into the robot's link poses, without a reset. RDK fills in the robot's kinematics template, `kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout its MJCF comes from (`assets/` by default), so no internet access is needed. Nothing is written to disk: the app pulls the calibration on every start.

Calibration needs Remote Mode on, and supports every model Flexiv Sim Assets has a kinematics template for: the Rizon series, Enlight L, Enlight LL and the MICO series. Otherwise the app logs a warning and keeps the nominal kinematics. To use a calibrated MJCF in your own scenes, export one with [tools/calibration/export_calibrated_mjcf.py](tools/calibration/README.md).

## Dual-arm robots (MICO, Enlight LL)

A dual-arm robot is **one** robot: one serial number and one controller drive both arms and any waist joints. It is one robot block in the configuration file, with one Elements Studio.

1. In `examples/mico_app_config.yaml`, set `serial_number` to your simulated robot and `mjcf` to the same model. Keep `initial_q`, the home pose Elements Studio v3E.2 starts a MICO at; for a MICO Core, which has no waist, drop its first two values. For an Enlight LL, use `enlight_ll_app_config.yaml`: its arms overlap at the origin until the app calibrates it.
2. Start the bridge app with that file:

       .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/mico_app_config.yaml

The app uses the joint order of the MJCF, prints it at startup, and `initial_q` follows it. Each arm can carry a gripper on `left_arm_flange` or `right_arm_flange`, opened and closed by `DOUT[0]`/`DOUT[1]` for the first and `DOUT[2]`/`DOUT[3]` for the second, unless the gripper's `dout_open` and `dout_close` say otherwise.

## Multiple robots

Each robot needs its own Elements Studio, so its own computer. `examples/multi_robot_app_config.yaml` sets up two single-arm robots.

1. Connect a second computer to this one by a **wired** link, either directly with IPv4 set to "Shared to other computers", or through one router. Check that each pings the other.
2. Install Elements Studio on the second computer and create a simulated robot there.
3. Set each robot's `serial_number` in `multi_robot_app_config.yaml`, start the bridge app with it, then start each robot. Each one moves slightly in MuJoCo when it connects.

## Control and record the robots

Besides running projects in Elements Studio, you can reach the simulated robots from any computer on the same network:

* Drive them with [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), in real time or not, with Remote Mode on. The setup installs it into `.venv/`; [tools/rdk/](tools/rdk/) has examples.
* Record them with [Flexiv DDK](https://github.com/flexivrobotics/flexiv_ddk), at up to 1 kHz.

In Remote Mode, Elements Studio's jogging and free-drive controls are disabled.

## Joint motors with Elements Studio

Elements Studio simulates the motor of each Flexiv joint itself, and sends the torque of the spring and damper between that motor and the link. So for the joints it drives by torque, the app changes two things, and prints these joints at startup:

- **Armature.** Each joint of a Flexiv Sim Assets model has an armature, the inertia of its motor reflected through the gear, which is the right physics when your own code drives the robot. Elements Studio simulates that inertia, so the app sets the armature of these joints to 0, and the motor's inertia is counted once.
- **Damper.** Elements Studio computes each torque from the joint's state at the start of the physics step. The app applies the damper part of it implicitly, at the end of the step, which ensures stability on the light wrist links. At rest and in steady motion the robot gets exactly the torque Elements Studio sends.

To leave a joint as it is, e.g. one Elements Studio simulates no motor for, list it in the robot's `keep_armature_joints`, e.g. `keep_armature_joints: ["joint7"]`.

## Troubleshooting

| **Symptom**                                              | **Cause and fix**                                                                                                                                                                                                                          |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| The bridge app starts but never connects                 | The serial number does not match, *Connect* is off in Elements Studio, Elements Studio is not on the *External* physics engine, or a VPN or firewall blocks multicast. `tools/check_sim_plugin_connection.py <serial>` says what to check. |
| RDK: "Version of this client is incompatible with robot" | The RDK release is not for this Elements Studio. Re-run the setup with the right `--rdk-version`.                                                                                                                                          |
| The robot keeps its nominal kinematics                   | Remote Mode was off when it connected, or its model has no calibration support.                                                                                                                                                            |
| The app logs a joint count error and ignores commands    | The MJCF in the configuration file is not the model of the simulated robot.                                                                                                                                                                |
| A MICO stops right after connecting                      | Its `initial_q` is missing or wrong.                                                                                                                                                                                                       |
| Soft errors after restarting the bridge app              | The robot stayed connected. Clear them in Elements Studio, or toggle off *Connect* before restarting.                                                                                                                                      |

## Tests

The unit tests need no Elements Studio and no robot:

    .venv/bin/python -m unittest discover -s tests -t .

They load every robot MJCF and the scene of each configuration file, and check the example calibrations, the wrist force-torque sensor, the Grav gripper and `follow_target.py`.

## Repository layout

| **Folder**       | **Contents**                                                                                                                                    |
| ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `assets/`        | [Flexiv Sim Assets](https://github.com/flexivrobotics/flexiv_sim_assets), a submodule: robot and gripper MJCFs in `mjcf/`, kinematics templates |
| `examples/`      | The Flexiv-MuJoCo Bridge App, its configuration files, the follow-target example and its environments                                           |
| `flexiv_mujoco/` | The Python package the examples import: scene, robot, calibration and inverse kinematics                                                        |
| `tools/`         | Connection check, RDK examples, calibrated MJCF export                                                                                          |
| `tests/`         | Unit tests, which need no Elements Studio                                                                                                       |

The submodule is pinned to the Flexiv Sim Assets release this repo is tested with. To try another, point a robot's `mjcf` in the configuration file at a checkout of it.
