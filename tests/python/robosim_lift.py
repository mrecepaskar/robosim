"""A system in Python for python.sdf: holds its model at the height in <height> with a force."""
import ctypes  # one of the modules with a library of its own, which the package has to bring along
import json

from gz.math7 import Vector3d
from gz.msgs10.double_pb2 import Double
from gz.sim8 import Link, Model, World, world_entity
from gz.transport13 import Node


class Lift:
    def configure(self, entity, sdf, ecm, events):
        self.link = Link(Model(entity).canonical_link(ecm))
        self.link.enable_velocity_checks(ecm)
        self.height = json.loads(str(sdf.get_double("height")))
        self.gravity = World(world_entity(ecm)).gravity(ecm).z()
        self.node = Node()
        self.publisher = self.node.advertise("/lift/height", Double)
        assert ctypes.sizeof(ctypes.c_double) == 8

    def pre_update(self, info, ecm):
        if info.paused:
            return
        height, speed = self.link.world_pose(ecm).z(), self.link.world_linear_velocity(ecm)
        fall = speed.z() if speed else 0
        mass = 2
        self.link.add_world_force(ecm, Vector3d(0, 0, mass * (-self.gravity + 20 * (self.height - height) - 9 * fall)))

    def post_update(self, info, ecm):
        self.publisher.publish(Double(data=self.link.world_pose(ecm).z()))


def get_system():
    return Lift()
