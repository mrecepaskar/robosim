#!/usr/bin/env python3
"""The standard ROS 2 services for simulators (package simulation_interfaces) for a running robosim.

usage: source /opt/ros/jazzy/setup.bash; python3 simulator_services.py [--ros-args -r __ns:=/robosim]
Needs ros-jazzy-ros-gz-bridge and ros-jazzy-simulation-interfaces, and the GZ_PARTITION and GZ_IP of the simulator.
It speaks to the simulator over gz-transport only, so it also serves a plain Gazebo.
"""
import math
import os
import re
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose as GzPose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.stringmsg_v_pb2 import StringMsg_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from simulation_interfaces.action import SimulateSteps
from simulation_interfaces.msg import EntityCategory, EntityInfo, EntityState, Result, SimulationState, SimulatorFeatures, Spawnable
from simulation_interfaces.srv import (DeleteEntity, GetEntities, GetEntitiesStates, GetEntityInfo, GetEntityState, GetSimulationState,
                                       GetSimulatorFeatures, GetSpawnables, ResetSimulation, SetEntityState, SetSimulationState,
                                       SpawnEntity, StepSimulation)

OK, F = Result.RESULT_OK, SimulatorFeatures


class Failed(Exception):
    def __init__(self, code, text):
        super().__init__(text)
        self.code = code


def request(service, message, kind, reply, timeout):
    """Runs in a process of its own. The Gazebo bindings that come with ROS 2 Jazzy hold Python's lock while a
    request waits, and its answer waits behind a subscribed message that needs this lock."""
    global asker
    try:
        asker
    except NameError:
        asker = GzNode()
    return asker.request_raw(service, message, kind, reply, timeout)


def seconds(stamp):
    return stamp.sec + stamp.nsec * 1e-9


def rotation(before, after, dt):
    """Angular velocity in the world frame between two quaternions (w, x, y, z)."""
    a, b = before, after
    w = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    v = [-b[0] * a[1] + b[1] * a[0] - b[2] * a[3] + b[3] * a[2],
         -b[0] * a[2] + b[1] * a[3] + b[2] * a[0] - b[3] * a[1],
         -b[0] * a[3] - b[1] * a[2] + b[2] * a[1] + b[3] * a[0]]
    if w < 0:
        w, v = -w, [-x for x in v]
    size = math.sqrt(sum(x * x for x in v))
    return [x / size * 2 * math.atan2(size, w) / dt for x in v] if size > 1e-12 else [0.0, 0.0, 0.0]


class Simulator:
    """What the services need of the simulator, over gz-transport."""

    def __init__(self):
        self.node, self.lock = GzNode(), threading.Condition()
        self.world, self.stats, self.poses, self.speeds, self.pose_time, self.posed = None, None, {}, {}, None, 0
        self.moving = set()
        self.asker = ProcessPoolExecutor(2, mp_context=get_context("spawn"))

    def request(self, service, message, reply, timeout):
        ok, data = self.asker.submit(request, service, message.SerializeToString(), message.DESCRIPTOR.full_name,
                                     reply.DESCRIPTOR.full_name, timeout).result()
        answer = reply()
        if ok:
            answer.ParseFromString(data)
        return ok, answer

    def connect(self):
        ok, worlds = self.request("/gazebo/worlds", Empty(), StringMsg_V, 1000)
        if not ok or not worlds.data:
            return False
        self.world = worlds.data[0]
        self.node.subscribe(WorldStatistics, f"/world/{self.world}/stats", self.on_stats)
        self.node.subscribe(Pose_V, f"/world/{self.world}/pose/info", self.on_poses)
        self.node.subscribe(Pose_V, f"/world/{self.world}/dynamic_pose/info", self.on_moving)
        return True

    def on_moving(self, message):
        self.moving = {p.name for p in message.pose}

    def on_stats(self, message):
        with self.lock:
            self.stats = message
            self.lock.notify_all()

    def on_poses(self, message):
        now = seconds(message.header.stamp)
        new = {}
        for p in message.pose:
            # A model comes before its links, and a link may have the name of another model.
            new.setdefault(p.name, ((p.position.x, p.position.y, p.position.z), (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)))
        with self.lock:
            dt = now - self.pose_time if self.pose_time is not None else 0
            if dt < 0:
                self.poses, self.speeds = {}, {}
            elif dt > 0:
                self.speeds = {n: ([(a - b) / dt for a, b in zip(p, self.poses[n][0])], rotation(self.poses[n][1], q, dt))
                               for n, (p, q) in new.items() if n in self.poses}
            self.poses, self.pose_time, self.posed = new, now, self.posed + 1
            self.lock.notify_all()

    def ask(self, service, message, reply=Boolean, timeout=3000):
        ok, answer = self.request(f"/world/{self.world}/{service}", message, reply, timeout)
        if not ok:
            raise Failed(Result.RESULT_OPERATION_FAILED, f"the simulator does not answer on {service}")
        if reply is Boolean and not answer.data:
            raise Failed(Result.RESULT_OPERATION_FAILED, f"the simulator refused: {service}")
        return answer

    def wait(self, true, timeout=5.0, what="the simulator"):
        with self.lock:
            if not self.lock.wait_for(true, timeout):
                raise Failed(Result.RESULT_OPERATION_FAILED, f"no answer in time: {what}")

    def fresh(self):
        """Waits for the next messages, so that an answer is not older than the question. A plain Gazebo
        sends none while it is paused; then the last ones still hold."""
        with self.lock:
            stats, posed = self.stats, self.posed
            self.lock.wait_for(lambda: self.stats is not stats and self.posed != posed, 0.5)

    def models(self):
        return {m.name: m for m in self.ask("scene/info", Empty(), Scene).model}

    def paused(self):
        self.fresh()
        return self.stats.paused

    def pause(self, wanted):
        self.ask("control", WorldControl(pause=wanted))
        self.wait(lambda: self.stats.paused == wanted, what="pause")

    def step(self, steps):
        if not self.paused():
            raise Failed(Result.RESULT_INCORRECT_STATE, "pause the simulation first")
        if not 0 < steps < 2**32:
            raise Failed(Result.RESULT_OPERATION_FAILED, "the number of steps is not valid")
        start = last = seconds(self.stats.sim_time)
        self.ask("control", WorldControl(pause=True, multi_step=steps))
        since, limit = time.monotonic(), time.monotonic() + 600
        while time.monotonic() < limit:  # done when the time has moved and stands still again
            self.fresh()
            now = seconds(self.stats.sim_time)
            if now != last:
                last, since = now, time.monotonic()
            elif now > start and self.stats.paused and time.monotonic() - since > 0.3:
                return
            elif now == start and time.monotonic() - since > 5:
                break
        raise Failed(Result.RESULT_OPERATION_FAILED, "the steps did not finish")


class Services(Node):
    def __init__(self, sim):
        super().__init__("simulation_interfaces")
        self.sim = sim
        one, many = MutuallyExclusiveCallbackGroup(), ReentrantCallbackGroup()
        for kind, name, work, group in (
                (GetSimulatorFeatures, "get_simulator_features", self.features, many), (GetEntities, "get_entities", self.entities, many),
                (GetEntityState, "get_entity_state", self.state, many), (GetEntitiesStates, "get_entities_states", self.states, many),
                (GetEntityInfo, "get_entity_info", self.info, many), (GetSimulationState, "get_simulation_state", self.running, many),
                (GetSpawnables, "get_spawnables", self.spawnables, many), (SetEntityState, "set_entity_state", self.place, one),
                (SpawnEntity, "spawn_entity", self.spawn, one), (DeleteEntity, "delete_entity", self.delete, one),
                (SetSimulationState, "set_simulation_state", self.run, one), (ResetSimulation, "reset_simulation", self.reset, one),
                (StepSimulation, "step_simulation", self.step, one)):
            self.create_service(kind, name, self.guarded(work), callback_group=group)
        self.action = ActionServer(self, SimulateSteps, "simulate_steps", self.simulate, callback_group=one)

    def guarded(self, work):
        def call(request, response):
            if not hasattr(response, "result"):  # get_simulator_features
                work(request, response)
                return response
            try:
                response.result = Result(result=OK)
                work(request, response)
            except Failed as e:
                response.result = Result(result=e.code, error_message=str(e))
            return response
        return call

    def features(self, _, response):
        response.features.features = [F.SPAWNING, F.DELETING, F.SPAWNING_RESOURCE_STRING, F.ENTITY_CATEGORIES, F.ENTITY_STATE_GETTING,
                                      F.ENTITY_STATE_SETTING, F.ENTITY_INFO_GETTING, F.SPAWNABLES, F.SIMULATION_RESET, F.SIMULATION_STATE_GETTING,
                                      F.SIMULATION_STATE_SETTING, F.SIMULATION_STATE_PAUSE, F.STEP_SIMULATION_SINGLE, F.STEP_SIMULATION_MULTIPLE,
                                      F.STEP_SIMULATION_ACTION]
        response.features.spawn_formats = ["sdf", "urdf"]

    def category(self, model):
        # Gazebo leaves is_static empty in its scene, but gives the poses of what can move apart.
        return EntityCategory.CATEGORY_STATIC_OBJECT if model.name not in self.sim.moving else EntityCategory.CATEGORY_DYNAMIC_OBJECT

    def chosen(self, filters):
        if filters.tags.tags or filters.bounds.points:
            raise Failed(Result.RESULT_FEATURE_UNSUPPORTED, "entities can only be chosen by name and category")
        try:
            fits = re.compile(filters.filter)
        except re.error as e:
            raise Failed(Result.RESULT_OPERATION_FAILED, f"not a regular expression: {e}")
        wanted = {c.category for c in filters.categories}
        return sorted(n for n, m in self.sim.models().items() if (not filters.filter or fits.fullmatch(n)) and (not wanted or self.category(m) in wanted))

    def entities(self, request, response):
        response.entities = self.chosen(request.filters)

    def need(self, name):
        model = self.sim.models().get(name)
        if model is None:
            raise Failed(Result.RESULT_NOT_FOUND, f"no entity {name}")
        return model

    def state_of(self, name):
        state = EntityState()
        state.header.frame_id = "world"
        with self.sim.lock:
            if name not in self.sim.poses:
                raise Failed(Result.RESULT_NOT_FOUND, f"no pose of {name}")
            (p, q), t = self.sim.poses[name], self.sim.pose_time
            v, w = self.sim.speeds.get(name, ([0.0] * 3, [0.0] * 3))
        state.header.stamp.sec, state.header.stamp.nanosec = int(t), int(round((t % 1) * 1e9)) % 10**9
        state.pose.position.x, state.pose.position.y, state.pose.position.z = p
        o = state.pose.orientation
        o.w, o.x, o.y, o.z = q
        state.twist.linear.x, state.twist.linear.y, state.twist.linear.z = v
        state.twist.angular.x, state.twist.angular.y, state.twist.angular.z = w
        return state

    def state(self, request, response):
        self.need(request.entity)
        self.sim.fresh()
        response.state = self.state_of(request.entity)

    def states(self, request, response):
        names = self.chosen(request.filters)
        self.sim.fresh()
        response.entities, response.states = names, [self.state_of(n) for n in names]

    def info(self, request, response):
        response.info = EntityInfo(category=EntityCategory(category=self.category(self.need(request.entity))))

    def pose(self, pose: Pose, frame, error):
        if frame not in ("", "world"):
            raise Failed(error, f"poses are taken in the frame world, not {frame}")
        o = pose.orientation
        size = math.sqrt(o.w**2 + o.x**2 + o.y**2 + o.z**2)
        if not math.isfinite(size + pose.position.x + pose.position.y + pose.position.z) or size < 1e-6:
            raise Failed(error, "the pose is not valid")
        out = GzPose()
        out.position.x, out.position.y, out.position.z = pose.position.x, pose.position.y, pose.position.z
        out.orientation.w, out.orientation.x, out.orientation.y, out.orientation.z = o.w / size, o.x / size, o.y / size, o.z / size
        return out

    def place(self, request, response):
        self.need(request.entity)
        t = request.state.twist
        if any((t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z)):
            raise Failed(Result.RESULT_FEATURE_UNSUPPORTED, "only the pose can be set, not the speed")
        pose = self.pose(request.state.pose, request.state.header.frame_id, SetEntityState.Response.INVALID_POSE)
        pose.name = request.entity
        self.sim.ask("set_pose/blocking", pose)

    def spawn(self, request, response):
        R = SpawnEntity.Response
        if not request.uri and not request.resource_string:
            raise Failed(R.NO_RESOURCE, "neither uri nor resource_string is given")
        if request.entity_namespace:
            raise Failed(Result.RESULT_FEATURE_UNSUPPORTED, "entity_namespace is not supported")
        pose = self.pose(request.initial_pose.pose, request.initial_pose.header.frame_id, R.INVALID_POSE)
        factory = EntityFactory(allow_renaming=False)
        factory.pose.CopyFrom(pose)
        if request.uri:
            path = request.uri.removeprefix("file://")
            if path.startswith("/") and not Path(path).exists():
                raise Failed(R.MISSING_ASSETS, f"no file {path}")
            factory.sdf = f"<sdf version='1.9'><include><uri>{'file://' + path if path.startswith('/') else path}</uri></include></sdf>"
            if path.endswith((".sdf", ".urdf")) and path.startswith("/"):
                factory.sdf = Path(path).read_text()
        else:
            factory.sdf = request.resource_string
        models, name = self.sim.models(), request.name
        if not name:
            found = re.search(r"<(?:model|robot)\b[^>]*\bname\s*=\s*[\"']([^\"']+)", factory.sdf)
            name = found[1] if found else Path(request.uri.rstrip("/")).stem
        if not name:
            raise Failed(R.NAME_INVALID, "the entity has no name")
        if name in models:
            if not request.allow_renaming:
                raise Failed(R.NAME_NOT_UNIQUE, f"{name} exists already")
            name = next(f"{name}_{i}" for i in range(1, len(models) + 2) if f"{name}_{i}" not in models)
        factory.name = name
        try:
            self.sim.ask("create/blocking", factory)
        except Failed as e:
            raise Failed(R.RESOURCE_PARSE_ERROR, str(e))
        limit = time.monotonic() + 5
        while name not in self.sim.models():
            if time.monotonic() > limit:
                raise Failed(R.RESOURCE_PARSE_ERROR, f"{name} did not appear")
            time.sleep(0.1)
        response.entity_name = name

    def delete(self, request, response):
        self.need(request.entity)
        self.sim.ask("remove/blocking", Entity(name=request.entity, type=Entity.MODEL))
        limit = time.monotonic() + 5
        while request.entity in self.sim.models():
            if time.monotonic() > limit:
                raise Failed(Result.RESULT_OPERATION_FAILED, f"{request.entity} is still there")
            time.sleep(0.1)

    def running(self, _, response):
        response.state.state = SimulationState.STATE_PAUSED if self.sim.paused() else SimulationState.STATE_PLAYING

    def run(self, request, response):
        wanted = request.state.state
        if wanted not in (SimulationState.STATE_PAUSED, SimulationState.STATE_PLAYING):
            raise Failed(Result.RESULT_FEATURE_UNSUPPORTED, "only playing and paused can be chosen")
        if self.sim.paused() == (wanted == SimulationState.STATE_PAUSED):
            raise Failed(SetSimulationState.Response.ALREADY_IN_TARGET_STATE, "it is in that state already")
        self.sim.pause(wanted == SimulationState.STATE_PAUSED)

    def reset(self, request, response):
        if request.scope not in (ResetSimulation.Request.SCOPE_DEFAULT, ResetSimulation.Request.SCOPE_ALL):
            raise Failed(Result.RESULT_FEATURE_UNSUPPORTED, "only everything can be reset")
        paused, before = self.sim.paused(), seconds(self.sim.stats.sim_time)
        control = WorldControl(pause=paused)
        control.reset.all = True
        self.sim.ask("control", control)
        self.sim.wait(lambda: seconds(self.sim.stats.sim_time) < before or before == 0, what="reset")

    def step(self, request, response):
        self.sim.step(request.steps)

    def simulate(self, goal):
        result = SimulateSteps.Result(result=Result(result=OK))
        try:
            total, done = goal.request.steps, 0
            while done < total:
                if goal.is_cancel_requested:
                    goal.canceled()
                    return result
                part = min(max(1, total // 10), total - done)
                self.sim.step(part)
                done += part
                goal.publish_feedback(SimulateSteps.Feedback(completed_steps=done, remaining_steps=total - done))
            goal.succeed()
        except Failed as e:
            result.result = Result(result=e.code, error_message=str(e))
            goal.abort()
        return result

    def spawnables(self, request, response):
        folders = list(request.sources) or [f for f in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(":") if f]
        for folder in dict.fromkeys(folders):
            for config in sorted(Path(folder).glob("*/model.config")):
                response.spawnables.append(Spawnable(uri=f"model://{config.parent.name}"))


def main():
    rclpy.init()
    sim = Simulator()
    print("waiting for the simulator", flush=True)
    try:
        while not sim.connect():
            time.sleep(0.5)
        sim.wait(lambda: sim.stats is not None and sim.pose_time is not None, 30, "the first messages")
        node = Services(sim)
        node.get_logger().info(f"serving the world {sim.world}")
        executor = MultiThreadedExecutor(4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
