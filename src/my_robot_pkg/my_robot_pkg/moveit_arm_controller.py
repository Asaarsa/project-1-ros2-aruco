#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
import time

class MoveItArmController(Node):
    def __init__(self):
        super().__init__('moveit_arm_controller')
        self._client = ActionClient(self, MoveGroup, '/move_action')
        self._scene_pub = self.create_publisher(
            PlanningScene, '/planning_scene', 10)
        self.get_logger().info('Waiting for MoveGroup action server...')
        self._client.wait_for_server()
        self.get_logger().info('Connected! Ready to control arm.')

    def add_obstacle(self, x=0.2, y=0.2, z=0.15, name='box1'):
        obj = CollisionObject()
        obj.header.frame_id = 'base_link'
        obj.id = name
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.1, 0.1, 0.3]
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0
        obj.primitives = [box]
        obj.primitive_poses = [pose]
        obj.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.world.collision_objects = [obj]
        scene.is_diff = True
        self._scene_pub.publish(scene)
        self.get_logger().info(f'Obstacle "{name}" added at ({x},{y},{z})')

    def move_joints(self, j1, j2, j3):
        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        constraints = Constraints()
        for name, val in [('joint1',j1),('joint2',j2),('joint3',j3)]:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = val
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        goal.request.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        code = result_future.result().result.error_code.val
        if code == 1:
            self.get_logger().info(f'SUCCEEDED! j1={j1}, j2={j2}, j3={j3}')
        else:
            self.get_logger().error(f'FAILED! error_code={code}')

def main(args=None):
    rclpy.init(args=args)
    node = MoveItArmController()

    # Tambah 2 obstacle
    node.add_obstacle(x=0.15, y=0.15, z=0.2, name='box1')
    node.add_obstacle(x=-0.15, y=0.1, z=0.2, name='box2')
    time.sleep(1.0)

    # Gerak ke 3 pose berbeda
    node.move_joints(0.5, 0.8, -0.5)
    time.sleep(0.5)
    node.move_joints(-0.8, 0.5, -0.3)
    time.sleep(0.5)
    node.move_joints(0.0, 0.0, 0.0)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
