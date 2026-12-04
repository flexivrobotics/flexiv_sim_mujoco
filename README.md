# Flexiv MuJoCo

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)


## Overview

Flexiv MuJoCo connects **MuJoCo** to **Flexiv Elements Studio** through [Flexiv Sim Plugin](https://github.com/flexivrobotics/flexiv_sim_plugin). It demonstrates how to use the Flexiv Sim Plugin API alongside the MuJoCo Python API to relay robot control commands and physics state between Elements Studio and MuJoCo, so that simulated Flexiv robots are driven by the same force-torque controller used on real robots and can be programmed with the Flexiv RDK.

It is the MuJoCo counterpart of [Flexiv Isaac Sim](https://github.com/flexivrobotics/isaac_sim_ws), with the same bridge app, examples and tools. MuJoCo runs on the CPU, so it needs no NVIDIA GPU, and installs with `pip`.

```
┌─────────────────────────────────────────┐
│       User Program with RDK Client      │
│          (send robot commands)          │
└───────────────────┬─────────────────────┘
                    │ RDK API
                    ▼
┌─────────────────────────────────────────┐
│         Flexiv Elements Studio          │
│   (simulated controller + RDK Server)   │
└───────────────────┬─────────────────────┘
                    │ Flexiv Sim Plugin API
                    ▼
┌─────────────────────────────────────────┐
│              Flexiv MuJoCo              │
│  (Flexiv Sim Plugin API + MuJoCo API)   │
└───────────────────┬─────────────────────┘
                    │ MuJoCo API
                    ▼
┌─────────────────────────────────────────┐
│                 MuJoCo                  │
│            (physics engine)             │
└─────────────────────────────────────────┘
```


## Environment Compatibility

| **OS**                | **Platform** | **MuJoCo** | **Python interpreter** |
| --------------------- | ------------ | ---------- | ---------------------- |
| Linux (Ubuntu 22.04+) | x86_64       | v4.1+      | 3.12 or 3.14           |

Each release of Flexiv MuJoCo works with specific versions of Flexiv Elements Studio, Flexiv Sim Plugin, Flexiv RDK and Flexiv Sim Assets, listed in the COMPATIBILITY section of its [release notes](https://github.com/flexivrobotics/flexiv_sim_mujoco/releases). The [Flexiv SDK compatibility](https://flexivrobotics.github.io/flexiv_sdk_compatibility/) page lists the Elements Studio versions of each Flexiv Sim Plugin and Flexiv RDK release, to help pick versions that work together.

Flexiv MuJoCo's releases share their version numbers with Flexiv Isaac Sim's: a release works with the same Elements Studio, Flexiv Sim Plugin and Flexiv RDK as the Flexiv Isaac Sim release of the same major and minor version.

This `v2.x` branch is the release line for Elements Studio v3E.x, which simulates the Enlight and MICO series. Its latest release is for Elements Studio v3E.2, with Flexiv Sim Plugin 2.2, Flexiv RDK 2.2 and Flexiv Sim Assets v1.0.0. For Elements Studio v3E.1, check out the release for it: `git checkout v2.1.0`. For Elements Studio v3.11.x, which simulates the Rizon and AICO series, use the `v1.x` branch. For an earlier release, check out its release tag, e.g. `git checkout v1.5.0`.

Elements Studio v3E.2 simulates every robot in this repo's configuration files: the Enlight L, the Enlight LL, and the MICO Core, Plus and Ultra. A MICO has to start at the home pose of Elements Studio v3E.2's controller, which `examples/mico_app_config.yaml` sets with `initial_q`.


## Pre-requisites

Before using Flexiv MuJoCo, install Flexiv Elements Studio v3E.2 and create a simulated robot by following [Flexiv Elements Studio Setup](https://github.com/flexivrobotics/flexiv_sim_plugin/blob/v2.2.0/docs/elements_studio_setup.md).

Elements Studio runs on Ubuntu 22.04 only. On a newer Ubuntu, run it in a container instead of installing it, see [Run Elements Studio in a container](#run-elements-studio-in-a-container).

### Run Elements Studio in a container

`launch_elements_studio.sh` runs Elements Studio from its release package, unchanged, in an Ubuntu 22.04 container. It needs Docker Engine and a local display.

1. Extract the Elements Studio package, e.g. to `~/FlexivElementsStudio`. Don't run its `setup_FlexivElements.sh`: the container image already has what it installs.
2. Select the external physics engine, once per package, so that MuJoCo can connect:

       cd ~/FlexivElementsStudio && bash switch_physics_engine.sh

   Select *External* when prompted.
3. From this repo, start Elements Studio:

       bash launch_elements_studio.sh ~/FlexivElementsStudio

   The first launch builds the image, which takes a few minutes. Then the Elements Studio window opens; create a simulated robot in it as the setup guide describes.

The container runs as your user and keeps everything in the package folder, so the simulated robots you create persist. It shares this computer's network, so the Flexiv-MuJoCo Bridge App, RDK and DDK reach the simulated robot just as with a native install. For the same reason, only one Elements Studio can run on a computer at a time. To open a shell in the container instead, e.g. to debug, run `bash launch_elements_studio.sh ~/FlexivElementsStudio shell`; run `bash launch_elements_studio.sh -h` for all options.


## Setup

The setup creates a Python virtual environment in `.venv/`, with MuJoCo and the `flexivsimplugin` and `flexivrdk` Python packages. That plugin is the middleware connecting the Flexiv-MuJoCo Bridge App to Elements Studio. Everything else runs straight from this repo:

| **Folder**       | **Contents**                                                                                                                                                                                            |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `assets/`        | [Flexiv Sim Assets](https://github.com/flexivrobotics/flexiv_sim_assets), a git submodule: the MJCF of every Flexiv robot and gripper in `assets/mjcf/`, and their kinematics templates for calibration |
| `examples/`      | The Flexiv-MuJoCo Bridge App, its configuration files, the follow-target example, and in `examples/assets/` the example environments                                                                    |
| `flexiv_mujoco/` | The Python package the examples import: scene, robot, calibration and inverse kinematics                                                                                                                |
| `tools/`         | Connection check, RDK, and a calibrated MJCF export the bridge app does not need                                                                                                                        |
| `tests/`         | The unit tests, which need no Elements Studio                                                                                                                                                           |

Clone this repo with its submodule, the robot models:

    git clone --recurse-submodules https://github.com/flexivrobotics/flexiv_sim_mujoco.git

In a clone made without `--recurse-submodules`, `setup_ws.sh` fetches them, or run `git submodule update --init`. The submodule is pinned to the Flexiv Sim Assets release this repo is tested with; to try another release, point a robot's `mjcf` in the configuration file at a checkout of it.

From this repo, run the setup:

    bash setup_ws.sh

It needs Python 3.12 or 3.14, with its `venv` module (on Ubuntu, the `python3.12-venv` or `python3.14-venv` package). It uses `python3`; pass another with `--python`, e.g. `--python python3.12`. Run the commands in later sections from the root of this repo, with the environment's Python, `.venv/bin/python`.

The setup installs the newest 2.2.x release of `flexivsimplugin`, the release line this release supports, so re-running it picks up plugin bug fixes. To install a specific version instead, pass it with `--plugin-version`, e.g. `--plugin-version 2.2.0`.

Flexiv RDK only connects to the Elements Studio version it was released for. The setup installs the newest 2.2.x release, which is for Elements Studio v3E.2. To install a specific version instead, pass it with `--rdk-version`, and add `--rdk-test-pypi` for a release candidate on the PyPI test server. With the wrong release, RDK fails with "Version of this client is incompatible with robot", and the Bridge App keeps the robot's nominal kinematics.

## Verify setup

To verify that the setup is successful, run the example Python application:

    .venv/bin/python examples/follow_target.py

After the example program is up and running, double-click the blue `TargetCube` in the MuJoCo viewer to select it, then hold *Ctrl* and drag it with the right mouse button: the robot's flange should follow the cube. The flange keeps pointing down, so it follows wherever it can reach with that orientation, mostly in front of the robot.

Without a display, run it with `--headless`: it moves the cube to three positions in front of the robot, and reports how far the flange settles from each.

### Run Flexiv-MuJoCo Bridge App

1. Edit the configuration file `examples/single_arm_app_config.yaml` according to the instructions in it.
   Optionally, with the simulated robot started in Elements Studio, check that MuJoCo can reach it before starting the app:

       .venv/bin/python tools/check_sim_plugin_connection.py "Enlight L-123456"

   It reports for each serial number whether the plugin finds the robot, and what to check if not.
2. Start Flexiv-MuJoCo Bridge App using configurations in `single_arm_app_config.yaml`:

       .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/single_arm_app_config.yaml

3. The app will open the MuJoCo viewer and run the physics at 2 kHz in real time. Add `--headless` to run without the viewer, and `--duration <seconds>` to stop after a while.
4. Go back to Elements Studio. Go to *Settings* → *Remote Mode*, then enable Remote Mode and select *Ethernet* from the drop-down list; the app needs it to pull the robot's calibration through RDK, see [Robot calibration](#robot-calibration). Then restart the exited simulator by toggle on the *Connect* button.
5. Wait for the connection to establish. If the connection is successful, you should see in Elements Studio a robot at home pose with no error. The app then calibrates the robot, see below, and logs `Calibrated robot [...]`.

### Robot calibration

Each robot's kinematics are calibrated per unit, e.g. where an Enlight LL's two arms are mounted. The bundled MJCFs carry a model's nominal kinematics, so the app calibrates each robot in MuJoCo once it connects, in three steps:

1. It connects to the robot in Elements Studio with the nominal kinematics of the MJCF. The robot's RDK server is only reachable while it is connected.
2. It pulls the robot's calibrated kinematics through [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), which `setup_ws.sh` installs, while the physics loop keeps running. RDK needs Remote Mode (*Ethernet*) on in Elements Studio.
3. It writes them into that robot's link poses in the model. The joint positions stay, so the simulation runs on without a reset.

Nothing is written to disk, so the calibration is pulled again each time the app starts. The kinematics template RDK fills in is the robot's `kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout its MJCF comes from, `assets/` by default, so no internet access is needed. If the calibration cannot be pulled, e.g. because Remote Mode is off, the app logs a warning and the robot keeps the nominal kinematics. Calibration is supported for every model Flexiv Sim Assets has a kinematics template for: the Rizon series, the Enlight L, the Enlight LL and the MICO series; other models log a warning and keep the nominal kinematics.

To use a calibrated MJCF outside this app, e.g. in your own MuJoCo scenes, export one with [tools/calibration/export_calibrated_mjcf.py](tools/calibration/README.md).

### Verify everything is working

Drive the robot through RDK, with Remote Mode still on. [tools/rdk/joint_swing.py](tools/rdk/joint_swing.py) swings every joint of every arm of the robot around its home pose. Run it with the environment's Python, which `setup_ws.sh` installed RDK into, and check that the robot in MuJoCo swings with it:

    .venv/bin/python tools/rdk/joint_swing.py "Enlight L-123456" --amplitude 6 --cycles 3

In Remote Mode, Elements Studio's jogging and free-drive controls are disabled, so drive the robot through RDK, see [Control the simulated robot(s) programmatically](#control-the-simulated-robots-programmatically).

[tools/rdk/contact_force_check.py](tools/rdk/contact_force_check.py) presses the flange onto the ground, or a block's top with `--surface-z`, with force control, and checks the contact force Elements Studio measures; run it with `--help` for its options.

## After the first run

To restart the whole setup after the first run:

1. Start the Flexiv-MuJoCo Bridge app first.
2. Then start the simulated robot in Elements Studio.

If you have made some changes and need to restart the MuJoCo app:

1. Close Flexiv-MuJoCo Bridge app.
2. In Elements Studio, click *CHANGE CONNECTION*, then toggle off the *Connect* button to close the simulated robot. You do not need to exit the whole Elements Studio program.
3. Restart Flexiv-MuJoCo Bridge app.
4. Toggle on the *Connect* button to restart the simulated robot.

Alternatively, you can leave the simulated robot running and just restart the MuJoCo app. The simulated robot in Elements Studio will sync with MuJoCo after the app is restarted. However, soft error might occur and you can just clear them from Elements Studio and continue to normal operations.

## Dual-arm robots (MICO, Enlight LL)

A dual-arm robot, such as Enlight LL, MICO Core, MICO Plus or MICO Ultra, is **one** robot: one serial number and one controller drive both arms and any waist joints (external robot axes). So it is a single robot block in the configuration file, not two, and it needs only one Elements Studio.

1. Edit the configuration file `examples/mico_app_config.yaml`: set `serial_number` to the simulated robot you created in Elements Studio, and `mjcf` to the MJCF of the same model.
   Keep its `initial_q`: Elements Studio v3E.2's controller starts a MICO at that home pose, not at the one of the MJCF, and stops when the robot starts elsewhere. For a MICO Core, which has no waist, leave out the first two values.
   For an Enlight LL, use `enlight_ll_app_config.yaml` instead. Where its two arms are mounted is part of the robot's calibration, so the bundled `enlight_ll` MJCF has both arms at the origin, overlapping, until the app [calibrates the robot](#robot-calibration) once it connects.
2. Start Flexiv-MuJoCo Bridge App using configurations in `mico_app_config.yaml` (or `enlight_ll_app_config.yaml`):

       .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/mico_app_config.yaml

The robot states and commands carry joint values without joint names, so the app sends and applies them in the order the controller uses, which is the order of the robot's joints in its MJCF; the order is printed at startup, and `initial_q` uses the same order. If the controller's robot model has a different number of joints than the MJCF, the app logs an error and ignores the commands. Each arm can carry its own gripper, mounted on `left_arm_flange` or `right_arm_flange` and driven by its own pair of digital outputs (`DOUT[0]` / `DOUT[1]` open / close the first gripper, `DOUT[2]` / `DOUT[3]` the second, by default).

## Multi-robot support

This framework supports simulating and controlling multiple robots, each with its own Elements Studio. (`multi_robot_app_config.yaml` sets up two single-arm robots; for one robot with two arms, see [Dual-arm robots](#dual-arm-robots-mico-enlight-ll).)

1. Add multiple robots in the configuration file `examples/multi_robot_app_config.yaml`.
2. Start Flexiv-MuJoCo Bridge App using the updated configurations in `multi_robot_app_config.yaml`:

       .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/multi_robot_app_config.yaml

3. Find a second Ubuntu 22.04 computer, connect it to the first computer via Ethernet cable. Then on the first computer, check that this wired Ethernet connection is visible in the network settings, then change the IPv4 setting of this wired connection to "Shared to other computers". Alternatively, connect both computers to the same network router via **wired** connection.
4. Make sure both computers are able to ping each other.
5. Install Flexiv Elements Studio on the **second** computer, then create a new simulated robot. Now each computer has a robot controller with Elements Studio.
6. Start the first simulated robot on the first computer, then wait for connection with MuJoCo. You should see one of the robots in MuJoCo moves a little bit when the connection is established.
7. Start the second simulated robot on the second computer, then wait for connection with MuJoCo. You should see the other robot in MuJoCo moves a little bit when the connection is established.
8. Execute test projects from both Elements Studios and check that both robots are working in MuJoCo.

## Collect data from the simulated robot(s)

You can collect data from the simulated robot(s) using [Flexiv DDK](https://github.com/flexivrobotics/flexiv_ddk) (Data Distribution Kit) at up to 1kHz frequency:

1. Set up Flexiv DDK according to the instructions found in the repo.
2. Start the Flexiv-MuJoCo Bridge App and Elements Studio.
3. Run DDK programs to collect data from one or more simulated robots.

Note: the DDK program doesn't have to run on the same computer as the Elements Studio, it can be any computer that's under the same local network as the Elements Studio computer.

## Control the simulated robot(s) programmatically

Besides using the drag-and-drop graphical interface in Elements Studio to create projects to control the simulated robot(s), you can also control them programmatically using [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk) (Robotic Development Kit) in a real-time or non-real-time manner:

1. `setup_ws.sh` installs RDK into `.venv/`. To run RDK programs with another Python, set up Flexiv RDK according to the instructions found in the repo.
2. Start the Flexiv-MuJoCo Bridge App and Elements Studio, with Remote Mode on, as in [Run Flexiv-MuJoCo Bridge App](#run-flexiv-mujoco-bridge-app).
3. Run RDK programs to control one or more simulated robots.

   For example, [tools/rdk/joint_swing.py](tools/rdk/joint_swing.py) swings every joint of every arm of a robot around its home pose, so you can see both arms of a dual-arm robot move in MuJoCo:

       .venv/bin/python tools/rdk/joint_swing.py "Enlight LL-123456" --amplitude 6 --cycles 3

Note: the RDK program doesn't have to run on the same computer as the Elements Studio, it can be any computer that's under the same local network as the Elements Studio computer.

## Tests

The unit tests need no Elements Studio and no robot. Run them from the root of this repo:

    .venv/bin/python -m unittest discover -s tests -t .

They check that every robot MJCF loads into a scene and holds its pose, that the example calibrations of Flexiv Sim Assets put each flange where expected, the wrist force-torque sensor, the Grav gripper, `follow_target.py`, and the bridge app's scene of each configuration file.
