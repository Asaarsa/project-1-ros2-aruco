import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from example_interfaces.action import Fibonacci

class ActionServerNode(Node):
    def __init__(self):
        super().__init__('action_server_node')
        self._server = ActionServer(
            self, Fibonacci, 'fibonacci', self.execute_cb)
        self.get_logger().info('Action Server started!')

    async def execute_cb(self, goal_handle):
        self.get_logger().info(f'Executing goal: order={goal_handle.request.order}')
        feedback_msg = Fibonacci.Feedback()
        result = Fibonacci.Result()
        seq = [0, 1]
        for i in range(1, goal_handle.request.order):
            seq.append(seq[i] + seq[i-1])
            feedback_msg.sequence = seq
            goal_handle.publish_feedback(feedback_msg)
            self.get_logger().info(f'Feedback: {seq}')
        goal_handle.succeed()
        result.sequence = seq
        return result

def main(args=None):
    rclpy.init(args=args)
    node = ActionServerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
