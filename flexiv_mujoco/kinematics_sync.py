# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Pulls a robot's calibrated kinematics through Flexiv RDK. RDK's
# Model.SyncKinematicsYAML() fills in a template YAML, the nominal kinematics of
# the robot's model from flexiv_sim_assets (kinematics/<asset>.yaml), with the
# robot's own values.
#
# Needs only PyYAML, and flexivrdk for the sync itself, so it also runs without
# MuJoCo. Run as a script, it is the child process KinematicsSync starts:
#   python kinematics_sync.py <robot_sn> <template_yaml> <out_yaml>

import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

import yaml

# flexiv_sim_assets, the assets/ submodule of this repo, which holds the robot
# MJCFs and their nominal kinematics templates
BUNDLED_ASSETS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets")

# Models whose asset name does not follow from the model by the default rule
# (asset_name_for_model)
_ASSET_NAMES = {
    "EnlightL": "enlight_l",
    "EnlightLL": "enlight_ll",
}

# The prefix of every robot model name in flexiv_sim_assets' mjcf/, e.g.
# flexiv_rizon_4s, which the asset name follows
MJCF_MODEL_PREFIX = "flexiv_"


def model_from_serial(robot_sn):
    """Model of a robot serial number: the part before the first '-', without
    spaces, e.g. "Rizon 4s-123456" -> "Rizon4s", "Enlight L-zAVAA2" -> "EnlightL"."""
    return robot_sn.split("-")[0].strip().replace(" ", "")


def robot_name_from_serial(robot_sn):
    """Name of a robot in MuJoCo, which prefixes its bodies, joints and
    actuators, e.g. "Enlight L-zAVAA2" -> "EnlightL_zAVAA2". Elements Studio
    displays serial numbers with a space in the model name, so stripping spaces
    is required, not cosmetic. This is also exactly how the plugin derives its own
    topic suffix."""
    return robot_sn.replace(" ", "").replace("-", "_")


def asset_name_for_model(model):
    """Asset name of a model, e.g. "Rizon4s" -> "rizon_4s"."""
    if model in _ASSET_NAMES:
        return _ASSET_NAMES[model]
    return re.sub(r"(?<=[A-Za-z])(?=\d)", "_", model).lower()


def asset_name_for_mjcf(mjcf_path):
    """Asset name of a flexiv_sim_assets robot MJCF, from its file name, e.g.
    ".../mjcf/flexiv_rizon_4s/flexiv_rizon_4s.xml" -> "rizon_4s"."""
    name = os.path.splitext(os.path.basename(mjcf_path))[0]
    if name.startswith(MJCF_MODEL_PREFIX):
        name = name[len(MJCF_MODEL_PREFIX):]
    return name


def template_path(asset, mjcf_path=None):
    """The nominal kinematics template of an asset, e.g. "rizon_4s": the one in
    the flexiv_sim_assets checkout the MJCF at mjcf_path comes from
    (<checkout>/mjcf/flexiv_<asset>/flexiv_<asset>.xml), so an MJCF and its
    template always match, or else the bundled one in assets/."""
    candidates = []
    if mjcf_path:
        checkout = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(mjcf_path))))
        candidates.append(os.path.join(checkout, "kinematics", f"{asset}.yaml"))
    candidates.append(os.path.join(BUNDLED_ASSETS_DIR, "kinematics", f"{asset}.yaml"))
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)
    raise FileNotFoundError(
        f"No kinematics template of [{asset}] in {candidates}. Is the assets/ submodule "
        f"initialized? Run: git submodule update --init"
    )


def sync_kinematics_yaml(robot_sn, template, out_path):
    """Write the robot's calibrated kinematics YAML to out_path: the template,
    filled in by RDK. Returns the number of joints synced."""
    shutil.copyfile(template, out_path)
    import flexivrdk

    robot = flexivrdk.Robot(robot_sn)
    return flexivrdk.Model(robot).SyncKinematicsYAML(out_path)


def load_kinematics(yaml_path):
    """The `kinematics` node of a kinematics YAML."""
    with open(yaml_path) as f:
        kine = (yaml.safe_load(f) or {}).get("kinematics")
    if not kine:
        raise ValueError(f"[{yaml_path}] has no top-level 'kinematics' node")
    return kine


class KinematicsSync:
    """Runs sync_kinematics_yaml() for one robot in a child process, so the
    caller keeps stepping the physics while RDK connects and syncs: the robot's
    RDK server only answers while its simulation runs.

    template is the robot's nominal kinematics template (template_path()). The
    YAML and the child's log go to a temporary directory, deleted once the
    result is read.
    """

    def __init__(self, robot_sn, template, timeout=60.0):
        self.robot_sn = robot_sn
        self._timeout = timeout
        self._start = time.monotonic()
        self._dir = tempfile.TemporaryDirectory(prefix="flexiv_kinematics_")
        self._yaml = os.path.join(self._dir.name, "kinematics.yaml")
        self._log_path = os.path.join(self._dir.name, "rdk.log")
        with open(self._log_path, "w") as log:
            self._proc = subprocess.Popen(
                [sys.executable, os.path.abspath(__file__), robot_sn, template, self._yaml],
                stdout=log,
                stderr=subprocess.STDOUT,
            )

    def poll(self):
        """None while the sync runs, then the synced `kinematics` node. Raises
        RuntimeError, with the end of the child's log, if the sync failed."""
        if self._proc.poll() is None:
            if time.monotonic() - self._start < self._timeout:
                return None
            self._proc.kill()
            self._proc.wait()
            return self._finish(f"no result after {self._timeout:.0f} s")
        if self._proc.returncode != 0:
            return self._finish(f"exit code {self._proc.returncode}")
        return self._finish(None)

    def cancel(self):
        """Stop the sync, e.g. when the app exits before it finished."""
        if self._proc.poll() is None:
            self._proc.kill()
            self._proc.wait()
        self._dir.cleanup()

    def _finish(self, error):
        try:
            if error is None:
                return load_kinematics(self._yaml)
            with open(self._log_path) as f:
                log = f.read().strip().splitlines()[-5:]
            raise RuntimeError(f"{error}: " + " | ".join(log))
        finally:
            self._dir.cleanup()


if __name__ == "__main__":
    n = sync_kinematics_yaml(sys.argv[1], sys.argv[2], sys.argv[3])
    print(f"Synced {n} joints")
