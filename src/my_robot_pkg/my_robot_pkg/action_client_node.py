import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from example_interfaces.action import Fibonacci

class ActionClientNode(Node):
    def __init__(self):
        super().__init__('action_client_node')
        self._client = ActionClient(self, Fibonacci, 'fibonacci')
        self.get_logger().info('Action Client started!')

    def send_goal(self, order):
        goal = Fibonacci.Goal()
        goal.order = order
        self._client.wait_for_server()
        self.get_logger().info(f'Sending goal: order={order}')
        self._future = self._client.send_goal_async(
            goal, feedback_callback=self.feedback_cb)
        self._future.add_done_callback(self.goal_response_cb)

    def feedback_cb(self, feedback):
        self.get_logger().info(
            f'Feedback: {list(feedback.feedback.sequence)}')

    def goal_response_cb(self, future):
        goal_handle = future.result()
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        result = list(future.result().result.sequence)
        self.get_logger().info(f'Result: {result}')
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = ActionClientNode()
    node.send_goal(10)
    rclpy.spin(node)
    node.destroy_node()

if __name__ == '__main__':
    main()
