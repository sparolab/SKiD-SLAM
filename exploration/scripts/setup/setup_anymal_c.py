#!/usr/bin/env python3
"""Prepare the pinned GBPlanner ANYmal C model for Gazebo 11 and CHAMP.

  exploration/scripts/setup/setup_anymal_c.py            # fetch + generate into skid_hardware/generated
  exploration/scripts/setup/setup_anymal_c.py --check    # verify the generated files against PROVENANCE.json

The output folder (exploration/ros1/skid_hardware/generated, not in the repository; it holds the
upstream licence as UPSTREAM_LICENSE and the checksums in PROVENANCE.json) is what the skid_hardware package
builds against; exploration/scripts/setup/setup_workspace.sh takes the same folder from elsewhere with SKIDPP_ANYMAL_C_GENERATED.
Needs git, numpy and scipy (python3-numpy / python3-scipy of the image are enough) and network access to github.com.

Only the description is imported, not GBPlanner/Garden or its navigation stack.
Joint frames are expressed in body-aligned axes at q=0 because CHAMP's URDF
loader uses translations only. Visuals, collisions, inertia and joint axes are
transformed with the frames, so this does not change the physical mechanism.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]  # exploration/
REVISION = "f9904bb69392d2d46b2cbe939762f967a65daa14"
URL = "https://github.com/ntnu-arl/gbplanner_ros.git"
MODEL = "ugv_simulator/ugv_gazebo/models/anymal_c"
PACKAGE = ROOT / "ros1/skid_hardware"
LEGS = ("LF", "RF", "LH", "RH")


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path), *args], text=True).strip()


def fetch(source):
    if not (source / ".git").exists():
        source.mkdir(parents=True, exist_ok=True)
        if any(source.iterdir()):
            raise RuntimeError("Refusing nonempty non-Git source: " + str(source))
        git(source, "init")
        git(source, "remote", "add", "origin", URL)
    head = subprocess.run(["git", "-C", str(source), "rev-parse", "--verify", "HEAD"],
                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    if head.returncode:
        # Also resume our own empty cache after an interrupted first fetch.
        if git(source, "remote", "get-url", "origin") != URL or git(source, "status", "--porcelain"):
            raise RuntimeError("Refusing to initialize an unrelated/dirty source checkout")
        # Ubuntu 20.04's Git 2.25 requires partial-clone configuration before
        # accepting --filter on a fetch into an initialized repository.
        git(source, "config", "core.repositoryformatversion", "1")
        git(source, "config", "extensions.partialClone", "origin")
        git(source, "config", "remote.origin.promisor", "true")
        git(source, "config", "remote.origin.partialclonefilter", "blob:none")
        git(source, "fetch", "--depth=1", "--filter=blob:none", "origin", REVISION)
        git(source, "sparse-checkout", "init", "--cone")
        git(source, "sparse-checkout", "set", MODEL)
        git(source, "checkout", "--detach", "FETCH_HEAD")
    if git(source, "rev-parse", "HEAD") != REVISION:
        raise RuntimeError("Source must be pinned to " + REVISION)
    if git(source, "status", "--porcelain", "--", MODEL, "LICENSE"):
        raise RuntimeError("Source assets have local changes; refusing to import")


def pose(text):
    values = [float(x) for x in (text or "0 0 0 0 0 0").split()]
    result = np.eye(4)
    rotation = Rotation.from_euler("xyz", values[3:])
    result[:3, :3] = rotation.as_matrix() if hasattr(rotation, "as_matrix") else rotation.as_dcm()
    result[:3, 3] = values[:3]
    return result


def numbers(values):
    return " ".join("%.12g" % (0. if abs(v) < 1e-12 else v) for v in values)


def origin(parent, transform):
    rotation = (Rotation.from_matrix(transform[:3, :3]) if hasattr(Rotation, "from_matrix")
                else Rotation.from_dcm(transform[:3, :3]))
    ET.SubElement(parent, "origin", xyz=numbers(transform[:3, 3]),
                  rpy=numbers(rotation.as_euler("xyz")))


def geometry(parent, source):
    target = ET.SubElement(parent, "geometry")
    shape = list(source)[0]
    if shape.tag == "mesh":
        uri = shape.findtext("uri")
        if not uri.startswith("meshes/") or ".." in uri:
            raise ValueError("Unexpected mesh URI: " + uri)
        ET.SubElement(target, "mesh", filename="package://skid_hardware/generated/" + uri,
                      scale=shape.findtext("scale", "1 1 1"))
    elif shape.tag == "box":
        ET.SubElement(target, "box", size=shape.findtext("size"))
    elif shape.tag == "cylinder":
        ET.SubElement(target, "cylinder", radius=shape.findtext("radius"), length=shape.findtext("length"))
    elif shape.tag == "sphere":
        ET.SubElement(target, "sphere", radius=shape.findtext("radius"))
    else:
        raise ValueError("Unsupported geometry: " + shape.tag)


def convert(source):
    # This exact upstream SDF has a misspelled XML declaration (vserion).
    model = ET.fromstring(source.read_text().split("?>", 1)[1]).find("model")
    assert len(model.findall("joint")) == 12 and len(model.findall("link")) == 13
    assert not model.findall(".//plugin")
    robot = ET.Element("robot", name="skid_anymal_c")
    robot.append(ET.Comment("Generated from gbplanner_ros " + REVISION + "; see PROVENANCE.json and UPSTREAM_LICENSE"))
    frames = {link.get("name"): pose(link.findtext("pose")) for link in model.findall("link")}
    for source_link in model.findall("link"):
        name = source_link.get("name")
        link = ET.SubElement(robot, "link", name=name)
        # Same frame origin, but axes aligned with the model at zero joints.
        reframe = frames[name].copy()
        reframe[:3, 3] = 0.
        source_inertia = source_link.find("inertial")
        inertial = ET.SubElement(link, "inertial")
        origin(inertial, reframe @ pose(source_inertia.findtext("pose")))
        ET.SubElement(inertial, "mass", value=source_inertia.findtext("mass"))
        ET.SubElement(inertial, "inertia", **{e.tag: e.text for e in source_inertia.find("inertia")})
        for tag in ("collision", "visual"):
            for item in source_link.findall(tag):
                target = ET.SubElement(link, tag, name=item.get("name"))
                origin(target, reframe @ pose(item.findtext("pose")))
                geometry(target, item.find("geometry"))
        if name.endswith("_SHANK"):
            leg = name[:2]
            # The foot mesh origin is the toe frame used by the CHAMP config.
            foot = next(v for v in source_link.findall("visual") if leg + "_FOOT_visual" in v.get("name"))
            foot_transform = reframe @ pose(foot.findtext("pose"))
            foot_transform[:3, :3] = np.eye(3)
            ET.SubElement(robot, "link", name=leg + "_FOOT")
            joint = ET.SubElement(robot, "joint", name=leg + "_shank_fixed_" + leg + "_FOOT", type="fixed")
            ET.SubElement(joint, "parent", link=name)
            ET.SubElement(joint, "child", link=leg + "_FOOT")
            origin(joint, foot_transform)
            # The source has default contact properties. Set explicit Gazebo 11
            # friction on the actual collision-bearing shank, including the toe.
            contact = ET.SubElement(robot, "gazebo", reference=name)
            for key, value in (("mu1", "1.0"), ("mu2", "1.0")):
                ET.SubElement(contact, key).text = value
    for source_joint in model.findall("joint"):
        assert source_joint.get("type") == "revolute" and source_joint.find("pose") is None
        name = source_joint.get("name")
        parent, child = source_joint.findtext("parent"), source_joint.findtext("child")
        joint = ET.SubElement(robot, "joint", name=name, type="revolute")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        transform = np.eye(4)
        transform[:3, 3] = frames[child][:3, 3] - frames[parent][:3, 3]
        origin(joint, transform)
        axis = frames[child][:3, :3] @ np.fromstring(source_joint.findtext("axis/xyz"), sep=" ")
        ET.SubElement(joint, "axis", xyz=numbers(axis))
        ET.SubElement(joint, "limit", **{e.tag: e.text for e in source_joint.find("axis/limit")})
        dynamics = source_joint.find("axis/dynamics")
        ET.SubElement(joint, "dynamics", damping=dynamics.findtext("damping"), friction=dynamics.findtext("friction"))
        transmission = ET.SubElement(robot, "transmission", name=name + "_transmission")
        ET.SubElement(transmission, "type").text = "transmission_interface/SimpleTransmission"
        for tag in ("joint", "actuator"):
            component = ET.SubElement(transmission, tag, name=name if tag == "joint" else name + "_motor")
            ET.SubElement(component, "hardwareInterface").text = "hardware_interface/EffortJointInterface"
            if tag == "actuator":
                ET.SubElement(component, "mechanicalReduction").text = "1"
    # The 12 upstream camera sensors have no ROS plugins. The robot wrapper adds
    # exactly one chosen LiDAR and its IMU, preserving the existing input topics.
    return robot


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path, default=ROOT / "thirdparty/.gbplanner_anymal_c",
                        help="sparse checkout of the pinned gbplanner_ros (created when missing)")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    destination = PACKAGE / "generated"
    manifest = destination / "PROVENANCE.json"
    if args.check:
        record = json.loads(manifest.read_text())
        assert record["revision"] == REVISION
        for name, checksum in record["generated_sha256"].items():
            assert digest(destination / name) == checksum, name
        print("PASS: pinned ANYmal C description, meshes and textures")
        return
    fetch(args.source_root)
    source = args.source_root / MODEL
    destination.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source / "meshes", destination / "meshes", dirs_exist_ok=True)
    shutil.copy2(args.source_root / "LICENSE", destination / "UPSTREAM_LICENSE")
    robot = convert(source / "model.sdf")
    # minidom works on both host Python and Noetic's Python 3.8 (no ET.indent).
    from xml.dom import minidom
    (destination / "anymal_c.urdf").write_text(minidom.parseString(ET.tostring(robot)).toprettyxml(indent="  "))
    record = dict(repository=URL, revision=REVISION, source_model=MODEL + "/model.sdf",
                  source_sdf_sha256=digest(source / "model.sdf"),
                  transformations=["Body-aligned joint frames; physical geometry/inertia/axes preserved",
                                   "Added CHAMP toe frames and 12 effort transmissions",
                                   "Explicit toe/shank friction 1.0; camera sensors omitted"],
                  generated_sha256={str(p.relative_to(destination)): digest(p)
                                    for p in sorted(destination.rglob("*")) if p.is_file() and p != manifest})
    manifest.write_text(json.dumps(record, indent=2) + "\n")
    print("Prepared", destination)


if __name__ == "__main__":
    main()
