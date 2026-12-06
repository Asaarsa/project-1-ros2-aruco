import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

class ClientNode(Node):
    def __init__(self):
        super().__init__('client_node')
        self.client = self.create_client(SetBool, 'my_service')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for service...')
        self.send_request(True)

    def send_request(self, data):
        request = SetBool.Request()
        request.data = data
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        self.get_logger().info(f'Response: {response.message}')

def main(args=None):
    rclpy.init(args=args)
    node = ClientNode()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
