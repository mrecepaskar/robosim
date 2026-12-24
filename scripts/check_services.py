"""Calls every service of ros/simulator_services.py on the world tests/drop.sdf. Used by ros2_services_check.sh."""
import sys

import rclpy
from rclpy.action import ActionClient
from simulation_interfaces.action import SimulateSteps
from simulation_interfaces.msg import EntityCategory, Result, SimulationState
from simulation_interfaces.srv import (DeleteEntity, GetEntities, GetEntitiesStates, GetEntityInfo, GetEntityState, GetSimulationState,
                                       GetSimulatorFeatures, GetSpawnables, ResetSimulation, SetEntityState, SetSimulationState,
                                       SpawnEntity, StepSimulation)

rclpy.init()
node, failures = rclpy.create_node("check"), 0


def call(kind, name, /, **fields):
    client = node.create_client(kind, name)
    if not client.wait_for_service(20):
        sys.exit(f"services: FAIL, no {name}")
    future = client.call_async(kind.Request(**fields))
    rclpy.spin_until_future_complete(node, future, timeout_sec=20)
    answer = future.result() or sys.exit(f"services: FAIL, {name} does not answer")
    if getattr(answer, "result", None) and answer.result.result != Result.RESULT_OK:
        print("       ", name, "says", answer.result.result, answer.result.error_message)
    return answer


def true(what, ok, more=""):
    global failures
    failures += not ok
    print("ok  " if ok else "FAIL", what, more)


def height(name):
    return call(GetEntityState, "get_entity_state", entity=name).state


OK = Result.RESULT_OK
PAUSED, PLAYING = SimulationState(state=SimulationState.STATE_PAUSED), SimulationState(state=SimulationState.STATE_PLAYING)
SPHERE = """<sdf version='1.9'><model name='ball'><link name='l'><inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>
</inertial><collision name='c'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link></model></sdf>"""
URDF = """<robot name='rod'><link name='l'><inertial><mass value='1'/><inertia ixx='0.1' iyy='0.1' izz='0.1' ixy='0' ixz='0' iyz='0'/></inertial>
<collision><geometry><box size='1 1 1'/></geometry></collision></link></robot>"""

true("features", len(call(GetSimulatorFeatures, "get_simulator_features").features.features) >= 10)
names = call(GetEntities, "get_entities").entities
true("entities", "box" in names and "ground" in names, names)
r = GetEntities.Request()
r.filters.categories = [EntityCategory(category=EntityCategory.CATEGORY_STATIC_OBJECT)]
true("static entities", call(GetEntities, "get_entities", filters=r.filters).entities == [n for n in names if n != "box"])
true("info", call(GetEntityInfo, "get_entity_info", entity="box").info.category.category == EntityCategory.CATEGORY_DYNAMIC_OBJECT)
true("spawnables", call(GetSpawnables, "get_spawnables").result.result == OK)
true("pause", call(SetSimulationState, "set_simulation_state", state=PAUSED).result.result == OK)
true("pause again", call(SetSimulationState, "set_simulation_state", state=PAUSED).result.result == SetSimulationState.Response.ALREADY_IN_TARGET_STATE)
true("state", call(GetSimulationState, "get_simulation_state").state.state == SimulationState.STATE_PAUSED)

r = SpawnEntity.Request(name="", resource_string=SPHERE)
r.initial_pose.pose.position.x, r.initial_pose.pose.position.z = 5.0, 50.0
spawned = call(SpawnEntity, "spawn_entity", resource_string=SPHERE, initial_pose=r.initial_pose)
true("spawn", spawned.result.result == OK and spawned.entity_name == "ball", spawned.result.error_message)
again = call(SpawnEntity, "spawn_entity", resource_string=SPHERE, initial_pose=r.initial_pose)
true("the same name again", again.result.result == SpawnEntity.Response.NAME_NOT_UNIQUE)
r.initial_pose.pose.position.x = 9.0
again = call(SpawnEntity, "spawn_entity", resource_string=SPHERE, initial_pose=r.initial_pose, allow_renaming=True)
true("with another name", again.result.result == OK and again.entity_name == "ball_1", again.result.error_message)
r.initial_pose.pose.position.x = 13.0
robot = call(SpawnEntity, "spawn_entity", name="robot", resource_string=URDF, initial_pose=r.initial_pose)
true("a URDF robot", robot.result.result == OK and robot.entity_name == "robot", robot.result.error_message)
true("broken text", call(SpawnEntity, "spawn_entity", name="x", resource_string="<nonsense>").result.result == SpawnEntity.Response.RESOURCE_PARSE_ERROR)

before = height("ball")
true("steps", call(StepSimulation, "step_simulation", steps=500).result.result == OK)
after = height("ball")
passed = (after.header.stamp.sec - before.header.stamp.sec) + (after.header.stamp.nanosec - before.header.stamp.nanosec) * 1e-9
fell = before.pose.position.z - after.pose.position.z
true("exactly 500 steps", abs(passed - 0.5) < 1e-6 and abs(fell - 9.8 * 0.125) < 0.02, f"{passed:.4f} s, fell {fell:.3f} m")
actor = ActionClient(node, SimulateSteps, "simulate_steps")
actor.wait_for_server(10)
goal = actor.send_goal_async(SimulateSteps.Goal(steps=200))
rclpy.spin_until_future_complete(node, goal, timeout_sec=10)
done = goal.result().get_result_async()
rclpy.spin_until_future_complete(node, done, timeout_sec=30)
end = height("ball").header.stamp
true("200 steps as an action", done.result().result.result.result == OK and abs(end.sec + end.nanosec * 1e-9 - after.header.stamp.sec - after.header.stamp.nanosec * 1e-9 - 0.2) < 1e-6)

r = SetEntityState.Request(entity="ball")
r.state.pose.position.x, r.state.pose.position.z = -7.0, 30.0
true("move", call(SetEntityState, "set_entity_state", entity="ball", state=r.state).result.result == OK)
moved = height("ball").pose.position
true("it is there", abs(moved.x + 7) < 1e-3 and abs(moved.z - 30) < 1e-3, f"{moved.x:.3f} {moved.z:.3f}")
true("play", call(SetSimulationState, "set_simulation_state", state=PLAYING).result.result == OK)
true("steps only when paused", call(StepSimulation, "step_simulation", steps=1).result.result == Result.RESULT_INCORRECT_STATE)
speed = height("ball").twist.linear.z
true("it falls", speed < -0.5, f"{speed:.2f} m/s")
many = call(GetEntitiesStates, "get_entities_states")
true("all states", many.result.result == OK and len(many.states) == len(many.entities) >= 5)
true("delete", call(DeleteEntity, "delete_entity", entity="ball_1").result.result == OK)
true("it is gone", call(DeleteEntity, "delete_entity", entity="ball_1").result.result == Result.RESULT_NOT_FOUND)
true("reset", call(ResetSimulation, "reset_simulation").result.result == OK)
true("back at the start", height("box").header.stamp.sec < 3 and "ball" not in call(GetEntities, "get_entities").entities)
print("services:", "FAIL" if failures else "PASS")
sys.exit(failures > 0)
