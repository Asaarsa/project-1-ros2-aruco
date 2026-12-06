import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class FakeJointStates(Node):
    def __init__(self):
        super().__init__('fake_joint_states')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.1, self.publish_state)
        self.pos = 0.0

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['left_wheel_joint', 'right_wheel_joint']
        self.pos += 0.05
        msg.position = [self.pos, self.pos]
        msg.velocity = [0.0, 0.0]
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FakeJointStates()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
