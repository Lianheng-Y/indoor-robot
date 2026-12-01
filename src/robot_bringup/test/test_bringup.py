import importlib.util
import pathlib
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[3]


def load_indoor_scene():
    script = ROOT / "src/robot_bringup/scripts/indoor_scene.py"
    spec = importlib.util.spec_from_file_location("indoor_scene", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class BringupIntegrationTest(unittest.TestCase):
    def test_three_point_patrol_configuration(self):
        config = yaml.safe_load((ROOT / "src/robot_bringup/config/robot.yaml").read_text())
        task = config["task_manager"]["ros__parameters"]
        self.assertEqual(len(task["waypoint_x"]), 3)
        self.assertEqual(len(task["waypoint_y"]), 3)

    def test_tf_tree_has_one_parent_per_child(self):
        root = ET.parse(ROOT / "src/robot_description/urdf/robot.urdf").getroot()
        parents = {}
        for joint in root.findall("joint"):
            child = joint.find("child").attrib["link"]
            parent = joint.find("parent").attrib["link"]
            self.assertNotIn(child, parents, f"multiple parents for {child}")
            parents[child] = parent
        self.assertEqual(parents["base_link"], "base_footprint")
        self.assertEqual(parents["lidar_link"], "base_link")
        launch = (ROOT / "src/robot_bringup/launch/simulation.launch.py").read_text()
        self.assertEqual(launch.count('"--frame-id", "map"'), 1)
        self.assertIn('"--child-frame-id", "odom"', launch)

    def test_complete_patrol_launch_contains_task_nodes(self):
        launch = (ROOT / "src/robot_bringup/launch/simulation.launch.py").read_text()
        self.assertIn('executable="point_controller_node"', launch)
        self.assertIn('executable="task_manager_node"', launch)

    def test_default_waypoints_are_clear_of_furniture(self):
        scene = load_indoor_scene()
        waypoints = [(1.0, 0.0), (1.0, 1.0), (0.0, 0.0)]
        margin = 0.20
        for box in scene.scene_boxes():
            if not box.get("map", True) or box["shape"] != "box":
                continue
            x, y, _ = box["pos"]
            sx, sy, _ = box["size"]
            for wx, wy in waypoints:
                overlap = (
                    x - sx / 2.0 - margin < wx < x + sx / 2.0 + margin
                    and y - sy / 2.0 - margin < wy < y + sy / 2.0 + margin
                )
                self.assertFalse(overlap, f"waypoint ({wx},{wy}) overlaps {box['name']}")

    def test_indoor_scene_generates_sdf_and_map(self):
        scene = load_indoor_scene()
        self.assertGreater(len(scene.scene_boxes()), 20)
        sdf = (ROOT / "src/robot_description/worlds/indoor_world.sdf").read_text()
        self.assertIn('model name="apartment"', sdf)
        self.assertIn("wall_south", sdf)
        yaml_map = yaml.safe_load((ROOT / "src/robot_bringup/maps/demo_map.yaml").read_text())
        self.assertAlmostEqual(yaml_map["resolution"], 0.05)


if __name__ == "__main__":
    unittest.main()
