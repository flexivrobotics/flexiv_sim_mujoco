#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Export a calibrated MJCF of one robot: pull the robot's calibrated kinematics
# through Flexiv RDK, as the bridge app does, and save them into a copy of the
# robot's MJCF. The bridge app needs no such file: it calibrates each robot
# itself once it connects. See README.md next to this file.
#
#   python tools/calibration/export_calibrated_mjcf.py --robot-sn "Rizon 4-000001"

import argparse
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import mujoco

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO_DIR)

from flexiv_mujoco.calibration import apply_to_spec
from flexiv_mujoco.kinematics_sync import (
    BUNDLED_ASSETS_DIR,
    MJCF_MODEL_PREFIX,
    asset_name_for_mjcf,
    asset_name_for_model,
    load_kinematics,
    model_from_serial,
    robot_name_from_serial,
    sync_kinematics_yaml,
    template_path,
)

DEFAULT_OUT_DIR = os.path.join(REPO_DIR, "calibrated")


def bundled_mjcf(robot_sn):
    """The MJCF of a robot's model in assets/, e.g. assets/mjcf/flexiv_rizon_4/flexiv_rizon_4.xml."""
    asset = asset_name_for_model(model_from_serial(robot_sn))
    name = MJCF_MODEL_PREFIX + asset
    return os.path.join(os.path.abspath(BUNDLED_ASSETS_DIR), "mjcf", name, name + ".xml")


def export(mjcf_path, kinematics_yaml, out_dir, name):
    """Write <out_dir>/<name>/<name>.xml: the MJCF at mjcf_path with the calibrated kinematics
    of kinematics_yaml, which shares the source's meshes through a relative path, and a
    scene.xml around it. Returns the path of the calibrated MJCF."""
    folder = os.path.join(out_dir, name)
    os.makedirs(folder, exist_ok=True)
    spec = mujoco.MjSpec.from_file(mjcf_path)
    inertia_from_geom = spec.compiler.inertiafromgeom
    n = apply_to_spec(spec, load_kinematics(kinematics_yaml))
    source_dir = os.path.dirname(os.path.abspath(mjcf_path))
    spec.modelname = name
    root = ET.fromstring(spec.to_xml())
    # The copy shares the source's meshes. Set in the XML, not the spec, which
    # resolves its meshdir against the source when it writes the XML.
    compiler = root.find("compiler")
    compiler.set("meshdir", os.path.relpath(os.path.join(source_dir, spec.meshdir), folder))
    if inertia_from_geom == mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE:
        # MuJoCo leaves it out of the XML it writes
        compiler.set("inertiafromgeom", "false")
    ET.indent(root, space="  ")
    out_path = os.path.join(folder, name + ".xml")
    ET.ElementTree(root).write(out_path, encoding="unicode")

    # The source's scene, around the calibrated MJCF
    scene = os.path.join(source_dir, "scene.xml")
    if os.path.exists(scene):
        with open(scene) as f:
            text = f.read()
        source_name = os.path.splitext(os.path.basename(mjcf_path))[0]
        text = text.replace(f'file="{source_name}.xml"', f'file="{name}.xml"')
        text = text.replace(f'model="{source_name} scene"', f'model="{name} scene"')
        with open(os.path.join(folder, "scene.xml"), "w") as f:
            f.write(text)

    # The values applied, for the record
    shutil.copyfile(kinematics_yaml, os.path.join(folder, name + "_kinematics.yaml"))

    # Check that the copy loads on its own
    mujoco.MjModel.from_xml_path(out_path)
    print(f"Wrote {out_path}: {n} link poses calibrated")
    return out_path


def main(argv=None):
    parser = argparse.ArgumentParser(description="Export a calibrated MJCF of one robot.")
    parser.add_argument("--robot-sn", required=True,
                        help="The robot's serial number, e.g. 'Rizon 4-000001'; it names the output")
    parser.add_argument("--mjcf", help="The robot MJCF to calibrate (default: its model's in assets/mjcf/)")
    parser.add_argument("--kinematics",
                        help="A calibrated kinematics YAML to apply instead of pulling one through RDK, e.g. "
                             "one this tool wrote before")
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR, help="Where to write (default: calibrated/)")
    args = parser.parse_args(argv)

    mjcf_path = os.path.abspath(args.mjcf or bundled_mjcf(args.robot_sn))
    if not os.path.isfile(mjcf_path):
        parser.error(f"No MJCF at {mjcf_path}. Is the assets/ submodule initialized? Pass --mjcf otherwise.")
    name = robot_name_from_serial(args.robot_sn)
    os.makedirs(args.out_dir, exist_ok=True)

    kinematics = args.kinematics
    if kinematics is None:
        template = template_path(asset_name_for_mjcf(mjcf_path), mjcf_path)
        kinematics = os.path.join(args.out_dir, name + "_synced_kinematics.yaml")
        print(f"Pulling the calibration of robot [{args.robot_sn}] through RDK ...")
        joints = sync_kinematics_yaml(args.robot_sn, template, kinematics)
        print(f"Synced {joints} joints into {kinematics}")
    export(mjcf_path, kinematics, args.out_dir, name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
