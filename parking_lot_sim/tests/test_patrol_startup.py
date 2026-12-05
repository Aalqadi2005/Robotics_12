"""Startup regression using ROS-shaped stubs, without claiming a live ROS test."""

import ast
from collections import deque
import copy
import json
import math
from pathlib import Path
import sys
import subprocess
import time
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
import patrol_route
import map_grid
from parking_core import Footprint, behind_observed_bay_mouth, distance, in_box


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class Twist(Message):
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class ParameterStub:
    def __init__(self, name, value=None, **kwargs):
        self.name, self.value = name, value

    def to_parameter_msg(self):
        return self


class Future:
    def __init__(self, value=None, done=False):
        self.value, self.complete = value, done

    def done(self):
        return self.complete

    def result(self):
        return self.value


class ServiceClient:
    def __init__(self):
        self.ready = False
        self.requests, self.futures = [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        future = Future()
        self.futures.append(future)
        return future


class RosNodeStub:
    """Keep Node.handle protected, as it is in rclpy.Node."""

    @property
    def handle(self):
        return "underlying_ros_node"

    @handle.setter
    def handle(self, value):
        raise AttributeError("handle cannot be modified after node creation")

    def __init__(self, *args, **kwargs):
        self.logs = []
        self.subscriptions = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, error=self.logs.append)

    def create_publisher(self, *args, **kwargs):
        return Publisher()

    def create_subscription(self, *args, **kwargs):
        self.subscriptions.append(args)
        return object()

    def create_timer(self, *args, **kwargs):
        return object()

    def create_client(self, *args, **kwargs):
        return ServiceClient()


def load_node_class(filename, class_name):
    path = ROOT/"scripts"/filename
    tree = ast.parse(path.read_text(encoding="utf-8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    namespace = dict(vars(patrol_route))
    namespace.update(vars(map_grid))
    namespace.update({
        "__file__": str(path), "__name__": "node_startup_regression",
        "Node": RosNodeStub, "Parameter": ParameterStub,
        "Path": Path, "json": json, "math": math, "subprocess": subprocess, "time": time,
        "copy": copy,
        "QoSProfile": lambda **k: object(),
        "DurabilityPolicy": SimpleNamespace(TRANSIENT_LOCAL=1),
        "ReliabilityPolicy": SimpleNamespace(RELIABLE=1),
        "Buffer": lambda: object(), "TransformListener": lambda *a: object(),
        "ActionClient": lambda *a: SimpleNamespace(server_is_ready=lambda: False),
        "NavigateToPose": object, "RosPath": Message, "Bool": Message,
        "String": Message, "Int8": Message, "OccupancyGrid": Message, "Odometry": Message,
        "SetParameters": SimpleNamespace(Request=Message),
        "LaserScan": Message, "Twist": Twist, "qos_profile_sensor_data": object(),
        "GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4),
        "PointCloud2": Message,
        "PointField": type("PointField", (Message,), {"FLOAT32": 7, "UINT32": 6}),
    })
    helpers = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name != "main"]
    exec(compile(ast.Module(body=helpers+[node], type_ignores=[]), str(path), "exec"), namespace)
    return namespace[class_name]


class StartupTests(unittest.TestCase):
    def test_single_pass_searches_on_first_loop_and_keeps_two_lap_baseline(self):
        initialize = load_node_class("parking_mission.py", "ParkingMission").initialize_course
        config = ROOT/"config"
        robot = json.loads((config/"limo.json").read_text())
        course = json.loads((config/"patrol.json").read_text())
        origin = patrol_route.Point(0, 0, 0, 0)
        single = SimpleNamespace(single_pass=True, course=deque(), robot=robot, course_config=course,
                                 event=lambda kind: None)
        baseline = SimpleNamespace(single_pass=False, course=deque(), robot=robot, course_config=course)
        for mission in (single, baseline):
            initialize(mission, origin, (0, 0, 0))
        self.assertEqual([leg[0] for leg in baseline.course][:4],
                         ["mapping_entry", "mapping_loop", "return_home", "inspection_entry"])
        self.assertTrue(all(phase == "single_pass_search" for phase, _, _ in single.course))
        self.assertEqual([inspection[0]["id"] for _, _, inspection in single.course if inspection],
                         [1, 2, 3, 4, 5, 5])
        self.assertEqual(single.course[0][1][0], baseline.course[0][1][0])
        self.assertEqual(single.course[-1][1][-1], baseline.course[1][1][-1])

    def test_live_bay_rechecks_only_after_stopping_and_receiving_new_scans(self):
        confirm = load_node_class("parking_mission.py", "ParkingMission").confirm_live_bay
        point = patrol_route.Point(1, 0, 0, 0)
        plan = [(-1, [point, point])]
        calls = []
        node = SimpleNamespace(
            pending_bay=point, pending_stop_stamp=None, using_particle_pose=True, exploration=False,
            scan_stamps={"main": 1.0, "front": 1.0, "rear": 1.0},
            course=[("single_pass_search", [point]*5, None)], course_start=0,
            follower=SimpleNamespace(index=2), publish=lambda: None, event=lambda *a, **k: None,
            live_bay_plan=lambda *args: (point, plan), follow=lambda *args: calls.append(args))
        confirm(node, point, 0.10, 2.0)
        self.assertIsNone(node.pending_stop_stamp)
        confirm(node, point, 0.0, 2.1)
        node.scan_stamps.update(main=2.2, front=2.2)
        confirm(node, point, 0.0, 2.2)
        self.assertEqual(calls, [])
        node.scan_stamps["rear"] = 2.25
        confirm(node, point, 0.0, 2.3)
        self.assertEqual(calls, [(point, plan[0][1], plan)])
        self.assertIsNone(node.pending_bay)

    def test_exploration_rejects_a_bay_with_recent_motion_in_its_entrance(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        confirm = mission.confirm_exploration_bay
        confirm.__globals__["in_box"] = in_box
        confirm.__globals__["distance"] = distance
        confirm.__globals__["observed_parking_pose"] = lambda grid, bay, *args: bay
        bay = patrol_route.Point(1, 2, 0, 0)
        moving_point = np.array([[bay.x+1.8, bay.y]])
        events = []
        node = SimpleNamespace(
            exploration_bay=bay, pending_bay=bay, pending_stop_stamp=2.0,
            using_particle_pose=True, survey_trace=[], snapshot=lambda _: object(),
            scan_stamps={"main": 2.1, "front": 2.1, "rear": 2.1},
            settings={"single_pass_inspection_s": 2.0, "parking_clearance_m": 0.1,
                      "exploration_motion_memory_s": 14.0},
            footprint=SimpleNamespace(front=0.6, bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            motion_history=[(3.0, moving_point), (3.2, moving_point), (3.4, moving_point)],
            publish=lambda: None, event=lambda *args, **kwargs: None, transition=lambda *args: None,
            reject_exploration_bay=lambda point, reason: events.append((point, reason)))
        node.path_crosses_motion = lambda legs, now: mission.path_crosses_motion(node, legs, now)
        confirm(node, bay, 0.0, 3.9)
        self.assertIs(node.pending_bay, bay)
        confirm(node, bay, 0.0, 4.1)
        self.assertIsNone(node.pending_bay)
        self.assertEqual(events, [(bay, "moving_obstacle_in_mouth")])

    def test_exploration_reuses_its_bay_scoring_when_verifying_standstill(self):
        validate = load_node_class("parking_mission.py", "ParkingMission").validate_park
        checks, finished = [], []
        validate.__globals__["distance"] = distance
        bay = patrol_route.Point(1, 2, 0, 0)
        validate.__globals__["observed_parking_pose"] = lambda *args: checks.append(args) or bay
        grid = SimpleNamespace(area=lambda *args: (False, 1.0))
        node = SimpleNamespace(
            exploration=True, exploration_bay=bay, target=bay, joints=None, snapshot=lambda _: grid,
            settings={"parking_clearance_m": 0.1, "final_position_m": 0.32,
                      "final_yaw_deg": 10, "standstill_s": 1.5},
            footprint=SimpleNamespace(bounds=lambda *args, **kwargs: (-0.25, 0.6, 0.4)),
            survey_trace=[], park_anchor=None, stopped_since=None, active_station=None,
            finish=lambda state, reason, **kwargs: finished.append(state))
        validate(node, bay, 0.0, 3.0)
        self.assertEqual(finished, [])
        validate(node, bay, 0.0, 4.6)
        self.assertEqual(checks, [(grid, bay, node.footprint, 0.1, node.survey_trace)]*2)
        self.assertEqual(finished, ["parked"])

    def test_committed_reverse_tracking_error_stops_before_rechecking(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        changes, commands = [], []
        pose = patrol_route.Point(1, 2, 0, 0)
        node = SimpleNamespace(
            exploration=True, parking_locked=True, kind="parking", phase="executing_parking",
            follower=SimpleNamespace(legs=[(-1, [pose])]), retreat_requested=False,
            publish=lambda: commands.append((0.0, 0.0)), event=lambda *args, **kwargs: None,
            transition=lambda phase, detail: changes.append(phase))
        mission.replan(node, pose, 5.0, "tracking_error")
        self.assertEqual(commands, [(0.0, 0.0)])
        self.assertEqual(changes, ["holding_parking"])
        self.assertEqual(node.parking_hold, (5.0, "tracking_error", True))
        self.assertFalse(node.retreat_requested)

    def test_stopped_vehicle_inside_bay_is_verified_or_held_without_a_new_path(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        check.__globals__.update(distance=distance, behind_observed_bay_mouth=behind_observed_bay_mouth)
        target = patrol_route.Point(1, 2, 0, 0)
        footprint = Footprint(-0.55, 2.45, 1.28, 1.06)
        for lateral_error, expected in ((0.18, "verifying_park"), (0.52, "tracking_error")):
            with self.subTest(lateral_error=lateral_error):
                decisions = []
                node = SimpleNamespace(
                    parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
                    using_particle_pose=True, snapshot=lambda _: object(),
                    settings={"parking_clearance_m": 0.1, "final_position_m": 0.32},
                    exploration_bay=target, footprint=footprint, target=target,
                    transition=lambda phase, detail: decisions.append(phase),
                    finish_parking_hold=decisions.append)
                pose = patrol_route.Point(1, 2+lateral_error, 0, 0)
                check(node, pose, 0.07, 5.3)
                self.assertEqual(decisions, [])
                check(node, pose, 0.0, 5.4)
                self.assertEqual(decisions, [expected])

    def test_incomplete_insertion_retries_only_the_same_bay_in_reverse(self):
        mission = load_node_class("parking_mission.py", "ParkingMission")
        check = mission.recheck_committed_parking
        target = patrol_route.Point(1, 2, 0, 0)
        pose = patrol_route.Point(3, 2, 0, 0)
        check.__globals__.update(behind_observed_bay_mouth=behind_observed_bay_mouth,
                                 observed_parking_pose=lambda *args: target)
        grid, planned = object(), []
        node = SimpleNamespace(
            parking_hold=(5.0, "tracking_error", True), scan_stamps={"front": 5.2, "rear": 5.1},
            using_particle_pose=True, snapshot=lambda _: grid, settings={"parking_clearance_m": 0.1},
            exploration_bay=target, footprint=Footprint(-0.55, 2.45, 1.28, 1.06), target=target, survey_trace=[],
            parking_retry_used=False, parking_entry=[pose], navigation_alignment=(0, 0, 0),
            event=lambda *args, **kwargs: None,
            start_parking_reverse=lambda start, current, now: planned.append((start, current, now)) or True)
        check(node, pose, 0.0, 5.4)
        self.assertTrue(node.parking_retry_used)
        self.assertEqual(planned, [(pose, grid, 5.4)])


if __name__ == "__main__":
    unittest.main()
