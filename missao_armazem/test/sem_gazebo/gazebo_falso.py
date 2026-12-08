#!/usr/bin/env python3
"""Gazebo falso: publica /clock e /gazebo/model_states com my_robot e atende
/gazebo/set_entity_state (teleporte). So para testar a logica da missao."""
import time, rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Pose, Twist

class G(Node):
    def __init__(self):
        super().__init__('gazebo_falso')
        self.x = self.y = 0.0
        self.pc = self.create_publisher(Clock, '/clock', 10)
        self.pm = self.create_publisher(ModelStates, '/gazebo/model_states', 10)
        self.create_service(SetEntityState, '/gazebo/set_entity_state', self.set_cb)
        self.create_timer(0.02, self.pub)
    def set_cb(self, req, res):
        if req.state.name == 'my_robot':
            self.x, self.y = req.state.pose.position.x, req.state.pose.position.y
        res.success = True
        return res
    def pub(self):
        t = time.time(); c = Clock(); c.clock = Time(sec=int(t), nanosec=int((t % 1) * 1e9)); self.pc.publish(c)
        m = ModelStates(); p = Pose(); p.position.x, p.position.y = self.x, self.y
        m.name = ['ground_plane', 'my_robot']; m.pose = [Pose(), p]; m.twist = [Twist(), Twist()]
        self.pm.publish(m)

rclpy.init(); rclpy.spin(G())
