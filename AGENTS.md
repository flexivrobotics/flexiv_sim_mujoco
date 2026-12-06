# AGENTS.md

Instructions for coding agents in Flexiv MuJoCo. What the repo is and how a person uses it: [README.md](README.md). This file holds only what an agent needs on top of it.

## Helping someone use this repo

Before changing anything, ask for what the README cannot know:

* their Elements Studio version, which picks the branch or release (see the README's compatibility table) and the `flexivsimplugin` and `flexivrdk` versions;
* the serial number and model of each simulated robot, e.g. `Rizon 4-123456`, which go into the configuration file.

Then follow the README's quick start, and check each step before the next: `tools/check_sim_plugin_connection.py <serial>` before starting the bridge app, and `tools/rdk/joint_swing.py <serial>` after it. The person has to click in Elements Studio (*External* physics engine, Remote Mode, *Connect*); say exactly what to click, and wait for them.

## Commands

    bash setup_ws.sh                                           # creates .venv/
    bash launch_elements_studio.sh <package_dir>              # Elements Studio in a container, on Ubuntu newer than 22.04
    .venv/bin/python -m unittest discover -s tests -t .        # needs no Elements Studio
    .venv/bin/python examples/follow_target.py --headless      # needs no Elements Studio
    .venv/bin/python tools/check_sim_plugin_connection.py "<serial>"
    .venv/bin/python examples/flexiv_mujoco_bridge_app.py --config examples/<config>.yaml --headless --duration 60
    .venv/bin/python tools/rdk/joint_swing.py "<serial>" --amplitude 6 --cycles 3
    .venv/bin/python tools/rdk/contact_force_check.py --help

Run the unit tests after every change; add `--headless` wherever there is no display.

## Layout

* `examples/`: the bridge app and one configuration file per setup (single arm, multiple robots, AICO2).
* `flexiv_mujoco/`: the package the examples import: scene, robot, calibration, inverse kinematics.
* `tools/`: connection check, RDK scripts, calibrated MJCF export (has its own README).
* `tests/`: unit tests, which need no Elements Studio.
* `assets/`: the Flexiv Sim Assets submodule, pinned to a release. **Never edit it.** A model fix goes to that repo; here, only move the pin.

## Things that look like bugs but are not

* **Never connects, no error:** Elements Studio is not on the *External* physics engine, or a VPN or firewall blocks multicast. The plugin finds Elements Studio by multicast.
* **"Version of this client is incompatible with robot":** the `flexivrdk` release is not for this Elements Studio.
* **Nominal kinematics after connecting:** Remote Mode was off, or the model has no kinematics template in Flexiv Sim Assets (on v3.11.x, only the 7-DoF Rizon series has one).
* **An AICO2 arm does not move:** it is two robots, each with its own Elements Studio; the auxiliary robot needs the `dualRobotCommCfg.xml` settings in the README, and both must be started.
* **Joint count error:** the configuration file's MJCF is not the simulated robot's model. Joint values carry no names, so their order is the MJCF's, printed at startup.

## Changing code

* Flexiv Isaac Sim (`flexivrobotics/isaac_sim_ws`) is this repo's counterpart, with the same bridge app, configuration files, tools and version numbers. A change to shared behaviour belongs in both; say so in the pull request if it is made in one only.
* `setup_ws.sh` pins the `flexivsimplugin` and `flexivrdk` release lines to this branch's Elements Studio. Change them only with the README's compatibility table.
* Keep the README in step with any change to a command, flag or configuration key.
* Say which commands above you ran, and which need a person with Elements Studio.
* Branches: `feature/<name>` or `fix/<name>`, from the line's `vX.x` branch. Never commit a real robot serial number.
