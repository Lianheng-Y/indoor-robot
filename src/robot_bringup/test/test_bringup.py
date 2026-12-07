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

    def test_nav2_velocity_topics_use_twist(self):
        config = yaml.safe_load(
            (ROOT / "src/robot_bringup/config/nav2_params.yaml").read_text()
        )
        for node in (
            "controller_server",
            "behavior_server",
            "velocity_smoother",
            "collision_monitor",
            "docking_server",
            "following_server",
        ):
            self.assertFalse(config[node]["ros__parameters"]["enable_stamped_cmd_vel"])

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
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertEqual(launch.count('"--frame-id", "map"'), 1)
        self.assertIn('"--child-frame-id", "odom"', launch)

    def test_complete_patrol_launch_contains_task_nodes(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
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

    def test_indoor_scene_generates_mjcf(self):
        scene = load_indoor_scene()
        xml = (ROOT / "src/robot_description/worlds/indoor_world.xml").read_text()
        self.assertIn('<mujoco model="indoor_apartment">', xml)
        self.assertIn("wall_south", xml)
        # Apartment MJCF is generated from the same boxes as the SDF.
        for box in scene.scene_boxes():
            self.assertIn(f'name="{box["name"]}"', xml)

    def test_old_launches_removed_and_unified_entry_exists(self):
        for name in (
            "simulation.launch.py",
            "navigation.launch.py",
            "gazebo.launch.py",
            "real_robot.launch.py",
        ):
            self.assertFalse(
                (ROOT / "src/robot_bringup/launch" / name).exists(),
                f"{name} should be merged into robot.launch.py",
            )
        self.assertTrue((ROOT / "src/robot_bringup/launch/robot.launch.py").is_file())

    def test_unified_launch_has_all_backends_and_mujoco(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn('default_value="full"', launch)
        self.assertIn("mujoco_viewer.py", launch)
        self.assertIn("nav2_pose_bridge.py", launch)
        self.assertIn("gz_sim.launch.py", launch)
        self.assertIn("base_driver_node", launch)
        self.assertIn("point_controller_node", launch)
        self.assertIn("velocity_safety_node", launch)
        self.assertIn("task_manager_node", launch)
        self.assertIn("wasd_teleop", launch)
        # RViz is opt-in; MuJoCo is the default 3D window.
        self.assertIn("mujoco_viewer.py", launch)
        self.assertIn("navigate_to_pose_robot", launch)

    def test_nav2_launch_disables_unconfigured_costmap_filters(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn('"use_keepout_zones": "False"', launch)
        self.assertIn('"use_speed_zones": "False"', launch)

    def test_nav2_pose_bridge_uses_rclpy_action_client_api(self):
        bridge = (ROOT / "src/robot_bringup/scripts/nav2_pose_bridge.py").read_text()
        self.assertIn("self._client.wait_for_server(timeout_sec=3.0)", bridge)
        self.assertNotIn("wait_for_action_server", bridge)

    def test_mujoco_robot_matches_xacro_defaults(self):
        xacro = (ROOT / "src/robot_description/urdf/robot.xacro").read_text()
        self.assertIn('name="wheel_radius" default="0.10"', xacro)
        self.assertIn('name="wheel_width" default="0.05"', xacro)
        self.assertIn('name="wheel_separation" default="0.45"', xacro)
        self.assertIn('name="body_length" default="0.60"', xacro)
        self.assertIn('name="body_width" default="0.40"', xacro)
        self.assertIn('name="body_height" default="0.20"', xacro)
        viewer = (ROOT / "src/robot_bringup/scripts/mujoco_viewer.py").read_text()
        self.assertIn('self.declare_parameter("wheel_radius", 0.10)', viewer)
        self.assertIn('self.declare_parameter("wheel_width", 0.05)', viewer)
        self.assertIn('self.declare_parameter("wheel_separation", 0.45)', viewer)
        self.assertIn('self.declare_parameter("body_length", 0.60)', viewer)
        self.assertIn('self.declare_parameter("body_width", 0.40)', viewer)
        self.assertIn('self.declare_parameter("body_height", 0.20)', viewer)


if __name__ == "__main__":
    unittest.main()
