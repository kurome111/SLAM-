"""Check four driven wheels, support geometry, inertia and Nav2 clearance."""
import ast
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def origin(element):
    transform = np.eye(4)
    if element is None:
        return transform
    transform[:3, 3] = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
    roll, pitch, yaw = np.fromstring(element.get("rpy", "0 0 0"), sep=" ")
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    transform[:3, :3] = [
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ]
    return transform


def main():
    robot = ET.fromstring(subprocess.check_output([sys.argv[1], sys.argv[2]]))
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    links = {link.get("name"): link for link in robot.findall("link")}
    publisher = robot.find(
        ".//plugin[@name='gz::sim::systems::JointStatePublisher']")
    assert publisher is not None, "Missing Gazebo wheel joint state publisher"
    assert publisher.findtext("topic") == "/joint_states"
    movable = {j.get("name") for j in robot.findall("joint")
               if j.get("type") in ("continuous", "revolute", "prismatic")}
    published = {j.text for j in publisher.findall("joint_name")}
    wheel_names = [f"{position}_{side}_wheel" for position in ("front", "rear")
                   for side in ("left", "right")]
    expected_joints = {name + "_joint" for name in wheel_names}
    assert movable == published == expected_joints, "Four wheel joints must publish their state"
    assert "caster_link" not in links, "Four-wheel chassis still has a caster"
    drive = robot.find(".//plugin[@name='gz::sim::systems::DiffDrive']")
    assert drive is not None
    for side in ("left", "right"):
        assert {j.text for j in drive.findall(side + "_joint")} == {
            f"front_{side}_wheel_joint", f"rear_{side}_wheel_joint"}, "A wheel is not driven"

    def world(link):
        if link not in joints:
            return np.eye(4)
        joint = joints[link]
        return world(joint.find("parent").get("link")) @ origin(joint.find("origin"))

    total_mass = 0.0
    moment = np.zeros(3)
    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass = float(inertial.find("mass").get("value"))
        moment += mass * (world(name) @ origin(inertial.find("origin")))[:3, 3]
        total_mass += mass
    com = moment / total_mass
    contacts = []
    for wheel in wheel_names:
        name = wheel + "_link"
        collision = links[name].find("collision")
        point = (world(name) @ origin(collision.find("origin")))[:3, 3].copy()
        shape = collision.find("geometry")[0]
        assert shape.tag == "cylinder", "Expected cylindrical tires"
        radius, width = float(shape.get("radius")), float(shape.get("length"))
        assert np.isclose(radius, float(drive.findtext("wheel_radius")))
        point[2] -= radius
        contacts.append(point)
        axis = np.fromstring(joints[name].find("axis").get("xyz"), sep=" ")
        assert np.allclose(axis, [0, 1, 0]), "Wheel axes must share positive Y"
        tire = robot.find(f"gazebo[@reference='{name}']")
        direction = np.fromstring(tire.findtext("fdir1"), sep=" ")
        direction = origin(collision.find("origin"))[:3, :3] @ direction
        assert np.linalg.norm(np.cross(direction, axis)) < 1e-6, "Lateral friction must follow axle"
        assert 0 < float(tire.findtext("mu1")) < float(tire.findtext("mu2"))
        inertial = links[name].find("inertial")
        mass = float(inertial.find("mass").get("value"))
        inertia = inertial.find("inertia")
        actual = [float(inertia.get(key)) for key in ("ixx", "iyy", "izz")]
        transverse = mass * (3 * radius**2 + width**2) / 12
        assert np.allclose(actual, [transverse, mass * radius**2 / 2, transverse])
    contacts = np.array(contacts)
    assert np.unique(contacts[:, 0]).size == 2 and np.unique(contacts[:, 1]).size == 2
    assert np.isclose(np.ptp(contacts[:, 1]), float(drive.findtext("wheel_separation")))
    assert np.ptp(contacts[:, 0]) > 2 * radius, "Front and rear tires intersect"
    polygon = contacts[np.argsort(np.arctan2(contacts[:, 1], contacts[:, 0])), :2]
    edges = np.roll(polygon, -1, axis=0) - polygon
    offset = com[:2] - polygon
    margin = (edges[:, 0] * offset[:, 1] - edges[:, 1] * offset[:, 0]) / np.linalg.norm(edges, axis=1)
    print("COM (m):", com, "support edge margins (m):", margin)
    assert np.ptp(contacts[:, 2]) < 1e-6, "Ground contacts are not coplanar"
    assert np.max(np.abs(contacts[:, 2])) < 1e-6, "Tires must touch base_footprint ground plane"
    assert np.min(margin) > 0.05, "COM is outside or too close to the support edge"

    config = Path(sys.argv[2]).resolve().parents[1] / "config/nav2_stereo.yaml"
    params = yaml.safe_load(config.read_text())
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["footprint"] == glob["footprint"]
    footprint = np.array(ast.literal_eval(local["footprint"]))
    for name, link in links.items():
        for geometry_holder in list(link.findall("visual")) + list(link.findall("collision")):
            shape = geometry_holder.find("geometry")[0]
            transform = world(name) @ origin(geometry_holder.find("origin"))
            if shape.tag == "box":
                half = np.abs(transform[:3, :3]) @ (np.fromstring(shape.get("size"), sep=" ") / 2)
            elif shape.tag == "cylinder":
                axis = transform[:3, 2]
                half = float(shape.get("radius")) * np.sqrt(np.maximum(0, 1 - axis**2)) + float(shape.get("length")) / 2 * np.abs(axis)
            else:
                raise AssertionError("Unvalidated geometry: " + shape.tag)
            center = transform[:2, 3]
            assert np.all(center - half[:2] >= footprint.min(axis=0) + .005 - 1e-8), name
            assert np.all(center + half[:2] <= footprint.max(axis=0) - .005 + 1e-8), name
    follow = params["controller_server"]["ros__parameters"]["FollowPath"]
    smoother = params["velocity_smoother"]["ros__parameters"]
    for axis, kind, index in (("x", "linear", 0), ("theta", "angular", 2)):
        high = float(drive.findtext(f"max_{kind}_acceleration"))
        low = float(drive.findtext(f"min_{kind}_acceleration"))
        assert follow[f"acc_lim_{axis}"] == smoother["max_accel"][index] == high
        assert follow[f"decel_lim_{axis}"] == smoother["max_decel"][index] == low
    print("Four wheels driven; axes/inertia, tire friction, footprint and acceleration limits consistent")


if __name__ == "__main__":
    main()
