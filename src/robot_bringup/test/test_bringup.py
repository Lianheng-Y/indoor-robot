import importlib.util
import math
import os
from collections import deque
import pathlib
import runpy
import tempfile
import unittest
from unittest.mock import Mock, patch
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
    def test_compact_output_preserves_status_warnings_and_crashes(self):
        output = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/launch_output.py"))
        lock = "Failed init_port fastdds_port7000: open_and_lock_file failed"
        lines = list(output["compact_lines"]([
            "[INFO] [rviz2-1]: process started with pid [1]",
            "[rviz2-1] [INFO] [123.0] [rviz2]: Stereo is NOT SUPPORTED",
            lock, f"[rviz2-1] {lock}",
            "[startup_status.py-3] Nav2 导航   : 未就绪",
            "[safety-2] [WARN] [124.0] [velocity_safety]: blocking base motion",
            "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)",
            "[ERROR] [gazebo-4]: process has died [pid 4, exit code -2, cmd 'gz']",
            "[ERROR] [rviz2-1]: process has died [pid 1, exit code -11, cmd 'rviz2']",
        ]))
        self.assertEqual(len(lines), 5)
        self.assertIn("fastdds_port7000", lines[0])
        self.assertEqual(lines[1], "Nav2 导航   : 未就绪")
        self.assertIn("[WARN] [velocity_safety]: blocking base motion", lines[2])
        self.assertIn("exit code -11", lines[-1])

    def test_startup_retries_lost_nav_query_and_detects_rviz_and_teleop(self):
        status = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/startup_status.py"))
        node = Mock()
        node.declare_parameter.side_effect = lambda name, _: Mock(value=name in ("rviz", "teleop"))
        node.get_node_names.return_value = ["task_manager", "rviz2", "wasd_teleop"]
        client = node.create_client.return_value
        lost, active = Mock(), Mock()
        lost.done.return_value = False
        active.done.return_value = True
        active.exception.return_value = None
        active.result.return_value.current_state.label = "active"
        client.call_async.side_effect = [lost, active]
        with (
            patch("rclpy.spin_once"),
            patch("rclpy.spin_until_future_complete"),
            patch("time.monotonic", side_effect=range(10)),
        ):
            state, nav_status = status["_wait_summary"](node, 5.0)
        client.remove_pending_request.assert_called_once_with(lost)
        self.assertEqual(nav_status, "成功")
        self.assertTrue(state["nav2"] and state["rviz"] and state["teleop"])
        self.assertNotIn("mujoco", state)

    def test_teleop_leaves_cmd_vel_idle_after_stop(self):
        teleop = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/wasd_teleop.py"))
        keys = teleop["KeyState"]()
        self.assertIsNone(keys.get())
        with patch("time.monotonic", return_value=1.0) as clock:
            teleop["apply_key"]("w", keys)
            self.assertEqual(keys.get(), (1.0, 0.0, False))
            clock.return_value += 0.5
            self.assertEqual(keys.get(), (0.0, 0.0, False))
            self.assertIsNone(keys.get())
            teleop["apply_key"]("a", keys)
            teleop["apply_key"](" ", keys)
            self.assertEqual(keys.get(), (0.0, 0.0, False))
            self.assertIsNone(keys.get())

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

    def test_local_costmap_uses_static_map_and_passable_inflation(self):
        config = yaml.safe_load(
            (ROOT / "src/robot_bringup/config/nav2_params.yaml").read_text()
        )
        local = config["local_costmap"]["local_costmap"]["ros__parameters"]
        global_costmap = config["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertIn("static_layer", local["plugins"])
        self.assertLessEqual(local["inflation_layer"]["inflation_radius"], 0.25)
        self.assertLessEqual(global_costmap["inflation_layer"]["inflation_radius"], 0.25)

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

    def test_rviz_and_indoor_scene_use_map_frame(self):
        bringup = ROOT / "src/robot_bringup"
        rviz = yaml.safe_load((bringup / "config/rviz/default.rviz").read_text())
        self.assertEqual(rviz["Visualization Manager"]["Global Options"]["Fixed Frame"], "map")
        launch = (bringup / "launch/robot.launch.py").read_text()
        self.assertNotIn('"-f"', launch)
        # Nav2's bt_navigator already subscribes to RViz's /goal_pose.
        self.assertNotIn('executable="goal_relay.py"', launch)
        scene = (bringup / "scripts/indoor_scene.py").read_text()
        self.assertIn('declare_parameter("frame_id", "map")', scene)

    def test_complete_patrol_launch_contains_task_nodes(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn('executable="task_manager_node"', launch)
        self.assertIn("navigate_to_pose_robot", launch)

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

    def test_generated_map_matches_scene_y_coordinates_and_origin(self):
        scene = load_indoor_scene()
        with tempfile.TemporaryDirectory() as temporary_directory:
            path = pathlib.Path(temporary_directory) / "map.pgm"
            scene.write_map(path)

            tokens = []
            for line in path.read_text().splitlines():
                tokens.extend(line.split("#", 1)[0].split())
            magic, width, height, _, *pixels = tokens
            width = int(width)
            height = int(height)
            pixels = [int(pixel) for pixel in pixels]
            map_config = yaml.safe_load(
                (ROOT / "src/robot_bringup/maps/demo_map.yaml").read_text()
            )
            origin_x, origin_y, _ = map_config["origin"]
            resolution = map_config["resolution"]

            def pixel_at(x, y):
                column = int((x - origin_x) / resolution)
                row = int((origin_y + height * resolution - y) / resolution)
                return pixels[row * width + column]

            self.assertEqual(magic, "P2")
            self.assertEqual((width, height), (328, 328))
            self.assertEqual(pixel_at(-4.0, 6.27), 0)
            self.assertEqual(pixel_at(-4.0, -6.9), 254)

    def test_saved_scene_assets_match_generator(self):
        scene = load_indoor_scene()
        assets = [
            (scene.write_sdf, "src/robot_description/worlds/indoor_world.sdf"),
            (scene.write_mjcf, "src/robot_description/worlds/indoor_world.xml"),
            (scene.write_map, "src/robot_bringup/maps/demo_map.pgm"),
        ]
        with tempfile.TemporaryDirectory() as temporary_directory:
            for generate, relative_path in assets:
                with self.subTest(asset=relative_path):
                    saved = ROOT / relative_path
                    generated = pathlib.Path(temporary_directory) / saved.name
                    generate(generated)
                    self.assertEqual(generated.read_bytes(), saved.read_bytes())

    def test_wide_doorways_and_furniture_routes_allow_turning(self):
        scene = load_indoor_scene()
        obstacles = [b for b in scene.scene_boxes() if b.get("map", True)]

        def clearance(x, y):
            distances = []
            for b in obstacles:
                dx = abs(x - b["pos"][0])
                dy = abs(y - b["pos"][1])
                if b["shape"] == "box":
                    distances.append(math.hypot(
                        max(0.0, dx - b["size"][0] / 2),
                        max(0.0, dy - b["size"][1] / 2)))
                else:
                    distances.append(max(0.0, math.hypot(dx, dy) - b["size"][0]))
            return min(distances)

        # Conservative 0.60 x 0.50 m envelope plus 0.36 m clearance.
        turning_radius = math.hypot(0.30, 0.25) + 0.36
        self.assertLess(turning_radius, 0.76)
        doors = [(-3.2, 2.6), (5.0, 2.6), (2.0, -3.6)]
        for x, y in doors:
            with self.subTest(door=(x, y)):
                self.assertAlmostEqual(clearance(x, y), 1.2)

        # These closed routes cover both sides of the furniture and all doors.
        routes = [
            [(0, 0), (0, -7.15), (-7.15, -7.15), (-7.15, 1.7), (0, 1.7), (0, 0)],
            [(-7.15, -4.3), (0, -4.3)],
            [(-7.15, -1.2), (-2.6, -1.2), (-2.6, 1.7)],
            [(0, -3.6), (2, -3.6), (3, -3.6), (3, -7.15), (7.1, -7.15),
             (7.1, -3.6), (3, -3.6), (3, 1.6), (6, 1.6), (6, -3.6)],
            [(-3.2, 1.7), (-3.2, 3.5), (-6.4, 3.5), (-6.4, 7.15),
             (-1.4, 7.15), (-1.4, 3.5), (-3.2, 3.5)],
            [(5, 1.6), (5, 3.5), (1.6, 3.5), (1.6, 6.8), (7.1, 6.8),
             (7.1, 3.5), (5, 3.5)],
        ]
        for route in routes:
            for start, end in zip(route, route[1:]):
                steps = math.ceil(math.dist(start, end) / 0.05)
                for i in range(steps + 1):
                    x = start[0] + (end[0] - start[0]) * i / steps
                    y = start[1] + (end[1] - start[1]) * i / steps
                    with self.subTest(position=(x, y)):
                        self.assertGreaterEqual(clearance(x, y), turning_radius)

    def test_generated_map_has_connected_turning_space_in_all_rooms(self):
        # Inflate the actual saved PGM by 0.75 m, including raster rounding.
        path = ROOT / "src/robot_bringup/maps/demo_map.pgm"
        tokens = []
        for line in path.read_text().splitlines():
            tokens.extend(line.split("#", 1)[0].split())
        width, height = map(int, tokens[1:3])
        pixels = list(map(int, tokens[4:]))
        config = yaml.safe_load(path.with_suffix(".yaml").read_text())
        resolution = config["resolution"]
        radius = math.ceil(0.75 / resolution)
        offsets = [(dx, dy) for dx in range(-radius, radius + 1)
                   for dy in range(-radius, radius + 1)
                   if dx * dx + dy * dy <= radius * radius]
        blocked = set()
        for row in range(height):
            for column in range(width):
                if pixels[row * width + column] == 0:
                    blocked.update((column + dx, row + dy) for dx, dy in offsets)

        def cell(x, y):
            return (int((x - config["origin"][0]) / resolution),
                    height - 1 - int((y - config["origin"][1]) / resolution))

        visited = {cell(0, 0)}
        queue = deque(visited)
        while queue:
            x, y = queue.popleft()
            for nx, ny in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if (0 <= nx < width and 0 <= ny < height and
                        (nx, ny) not in blocked and (nx, ny) not in visited):
                    visited.add((nx, ny))
                    queue.append((nx, ny))
        for point in [(-3.2, 2.6), (5, 2.6), (2, -3.6), (-6.4, 6.8),
                      (-1.4, 6.8), (1.6, 6.8), (7.1, 6.8), (-7.15, -7.15),
                      (7.1, -7.15), (6, -1), (3, -1)]:
            with self.subTest(point=point):
                self.assertTrue(cell(*point) in visited, f"unreachable turning space at {point}")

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

    def test_unified_launch_is_full_sim(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn("mujoco_viewer.py", launch)
        self.assertIn("nav2_pose_bridge.py", launch)
        self.assertIn("gz_sim.launch.py", launch)
        self.assertIn("task_manager_node", launch)
        self.assertIn("wasd_teleop", launch)
        self.assertIn("navigate_to_pose_robot", launch)
        # light / nav / real backends are not launched anymore.
        self.assertNotIn("base_driver_node", launch)
        self.assertNotIn("point_controller_node", launch)
        self.assertIn("velocity_safety_node", launch)

    def test_gazebo_commands_pass_through_laser_safety(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn('executable="velocity_safety_node"', launch)
        self.assertIn('"/cmd_vel_safe@geometry_msgs/msg/Twist]gz.msgs.Twist"', launch)
        self.assertNotIn('"/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"', launch)
        gazebo_drive = (ROOT / "src/robot_description/urdf/gazebo.xacro").read_text()
        self.assertIn("<topic>/cmd_vel_safe</topic>", gazebo_drive)
        safety = yaml.safe_load((ROOT / "src/robot_bringup/config/robot.yaml").read_text())
        safety_params = safety["velocity_safety"]["ros__parameters"]
        self.assertEqual(safety_params["stop_distance"], 0.32)
        self.assertEqual(safety_params["scan_timeout"], 0.5)

    def test_lyrical_preloads_nav2_plugins_in_scoped_group(self):
        from launch import LaunchContext
        from launch.actions import GroupAction, SetEnvironmentVariable

        launch = runpy.run_path(str(ROOT / "src/robot_bringup/launch/robot.launch.py"))
        with patch.dict(os.environ, ROS_DISTRO="lyrical", RMW_IMPLEMENTATION="rmw_fastrtps_cpp"), patch(
            "ament_index_python.packages.get_package_share_directory",
            side_effect=lambda pkg: str(ROOT / "src" / pkg),
        ):
            actions = launch["generate_launch_description"]().entities
        group = next(a for a in actions if isinstance(a, GroupAction))
        env = next(a for a in group.get_sub_entities() if isinstance(a, SetEnvironmentVariable))
        context = LaunchContext()
        self.assertEqual(context.perform_substitution(env.name[0]), "LD_PRELOAD")
        preload = context.perform_substitution(env.value[0])
        self.assertIn("libnav2_lifecycle_manager_core.so", preload)
        self.assertIn("libsimple_charging_dock.so", preload)
        self.assertIn("librmw_fastrtps_cpp.so", preload)

    def test_simulation_runner_shuts_down_nav2_before_signaling_launch(self):
        runner = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/run_simulation.py"))
        node = Mock()
        client = node.create_client.return_value
        process = Mock(pid=123)
        process.poll.return_value = None
        process.wait.side_effect = [KeyboardInterrupt(), 0]
        with (
            patch.object(runner["subprocess"], "Popen", return_value=process) as popen,
            patch.object(runner["signal"], "signal"),
            patch.object(runner["os"], "killpg") as killpg,
            patch.object(runner["rclpy"], "spin_until_future_complete") as spin,
        ):
            node.create_client.side_effect = lambda *_: popen.assert_not_called() or client
            killpg.side_effect = lambda *_: spin.assert_called_once()
            self.assertEqual(runner["run"](["ros2", "launch"], node), 0)
        popen.assert_called_once_with(["ros2", "launch"], start_new_session=True)
        client.call_async.assert_called_once()
        request = client.call_async.call_args.args[0]
        self.assertEqual(request.command, runner["ManageLifecycleNodes"].Request.SHUTDOWN)
        killpg.assert_called_once_with(123, runner["signal"].SIGINT)

    def test_shutdown_does_not_resend_unconfirmed_request(self):
        runner = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/run_simulation.py"))
        client = Mock()
        client.call_async.return_value.done.return_value = False
        with patch.object(runner["rclpy"], "spin_until_future_complete"):
            with self.assertRaisesRegex(TimeoutError, "响应超时"):
                runner["shutdown_nav2"](Mock(), client)
        client.call_async.assert_called_once()

    def test_simulation_runner_escalates_if_launch_does_not_exit(self):
        runner = runpy.run_path(str(ROOT / "src/robot_bringup/scripts/run_simulation.py"))
        process = Mock()
        node = Mock()
        node.create_client.return_value.wait_for_service.return_value = False
        process.pid = 456
        process.poll.return_value = None
        process.wait.side_effect = [
            KeyboardInterrupt(),
            runner["subprocess"].TimeoutExpired(["ros2", "launch"], 18.0),
            runner["subprocess"].TimeoutExpired(["ros2", "launch"], 5.0),
            -9,
        ]
        with (
            patch.object(runner["subprocess"], "Popen", return_value=process),
            patch.object(runner["signal"], "signal"),
            patch.object(runner["os"], "killpg") as killpg,
        ):
            self.assertEqual(runner["run"](["ros2", "launch"], node), -9)
        self.assertEqual(
            [call.args[1] for call in killpg.call_args_list],
            [runner["signal"].SIGINT, runner["signal"].SIGTERM, runner["signal"].SIGKILL],
        )

    def test_nav2_launch_disables_unconfigured_costmap_filters(self):
        launch = (ROOT / "src/robot_bringup/launch/robot.launch.py").read_text()
        self.assertIn('"use_keepout_zones": "False"', launch)
        self.assertIn('"use_speed_zones": "False"', launch)

    def test_slam_mode_uses_robot_slam_and_disables_static_localization(self):
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
        from launch.conditions import IfCondition

        context = LaunchContext()
        with patch(
            "ament_index_python.packages.get_package_share_directory",
            side_effect=lambda pkg: str(ROOT / "src" / pkg),
        ):
            launch = runpy.run_path(str(ROOT / "src/robot_bringup/launch/robot.launch.py"))
            actions = launch["generate_launch_description"]().entities
            includes = [
                child for action in actions
                for child in (action.get_sub_entities() if isinstance(action, GroupAction) else [action])
                if isinstance(child, IncludeLaunchDescription)
            ]
            slam = next(a for a in includes if a.condition is not None)
            source = slam.launch_description_source
            source.get_launch_description(context)
            self.assertTrue(source.location.endswith("robot_slam/launch/online_async_launch.py"))
        for action in actions:
            if isinstance(action, DeclareLaunchArgument) and action.name == "mapping":
                action.execute(context)
        self.assertEqual(context.launch_configurations["mapping"], "false")
        nav = next(dict(a.launch_arguments) for a in includes if "slam" in dict(a.launch_arguments))
        for value in ("true", "True", "1", "false", "False", "0"):
            with self.subTest(mapping=value):
                context.launch_configurations["mapping"] = value
                mapping = slam.condition.evaluate(context)
                self.assertEqual(mapping, value.lower() in ("true", "1"))
                self.assertFalse(IfCondition(nav["slam"]).evaluate(context))
                for key in ("use_localization", "serve_static_map"):
                    self.assertEqual(IfCondition(nav[key]).evaluate(context), not mapping)

    def test_slam_config_matches_gazebo(self):
        slam_config = yaml.safe_load(
            (ROOT / "src/robot_slam/config/mapper_params_online_async.yaml").read_text()
        )["slam_toolbox"]["ros__parameters"]
        self.assertEqual(slam_config["scan_topic"], "/scan")
        self.assertEqual(slam_config["mode"], "mapping")
        self.assertEqual(slam_config["map_frame"], "map")
        self.assertEqual(slam_config["odom_frame"], "odom")
        self.assertEqual(slam_config["base_frame"], "base_footprint")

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
