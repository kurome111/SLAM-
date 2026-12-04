"""Verify camera-to-IMU geometry against expanded robot, not another constant."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("robot_geometry", ROOT / "test/test_stereo_robot.py")
geometry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(geometry)


def load(path):
    class Loader(yaml.SafeLoader):
        pass
    Loader.add_constructor("tag:yaml.org,2002:opencv-matrix",
                           lambda loader, node: loader.construct_mapping(node, deep=True))
    return yaml.load(path.read_text().replace("%YAML:1.0", ""), Loader=Loader)


def main():
    robot = ET.fromstring(subprocess.check_output([sys.argv[1], str(ROOT / "urdf/stereo_robot.urdf.xacro")]))
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}

    def world(name):
        if name not in joints:
            return np.eye(4)
        joint = joints[name]
        return world(joint.find("parent").get("link")) @ geometry.origin(joint.find("origin"))

    config = load(ROOT / "config/vins_fusion/stereo_imu.yaml")
    body = world("imu_link")
    transforms = []
    for index, side in enumerate(("left", "right")):
        actual = np.linalg.inv(body) @ world(f"stereo_{side}_optical_frame")
        configured = np.array(config[f"body_T_cam{index}"]["data"]).reshape(4, 4)
        np.testing.assert_allclose(configured, actual, atol=1e-10)
        transforms.append(configured)
        camera = load(ROOT / "config/vins_fusion" / config[f"cam{index}_calib"])
        sensor = robot.find(f"gazebo[@reference='stereo_{side}_link']/sensor")
        assert camera["model_type"] == "PINHOLE"
        width = int(sensor.findtext("camera/image/width"))
        height = int(sensor.findtext("camera/image/height"))
        assert camera["image_width"] == config["image_width"] == width
        assert camera["image_height"] == config["image_height"] == height
        focal = width / (2 * np.tan(float(sensor.findtext("camera/horizontal_fov")) / 2))
        intrinsics = camera["projection_parameters"]
        assert abs(intrinsics["fx"] - focal) < .001
        assert abs(intrinsics["fy"] - focal) < .001
        # Gazebo's actual CameraInfo uses width/2, height/2, not pixel-index midpoint.
        assert intrinsics["cx"] == width / 2
        assert intrinsics["cy"] == height / 2
    relative = np.linalg.inv(transforms[0]) @ transforms[1]
    np.testing.assert_allclose(relative[:3, 3], [.1, 0, 0], atol=1e-10)
    imu = robot.find("gazebo[@reference='imu_link']/sensor")
    assert imu is not None and imu.get("type") == "imu"
    assert float(imu.findtext("update_rate")) >= 100
    assert imu.findtext("gz_frame_id") == "imu_link"
    assert imu.findtext("topic") == config["imu_topic"]
    for measurement in ("angular_velocity", "linear_acceleration"):
        for axis in "xyz":
            assert float(imu.findtext(f"imu/{measurement}/{axis}/noise/stddev")) > 0
    world = ET.parse(ROOT / "worlds/stereo_lab.world")
    assert world.find(".//plugin[@name='gz::sim::systems::Imu']") is not None
    assert config["imu"] == 1 and config["num_of_cam"] == 2
    print("PASS: IMU sensor, system, both camera intrinsics/extrinsics and stereo baseline")


if __name__ == "__main__":
    main()
