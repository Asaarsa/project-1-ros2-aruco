import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

class ServiceNode(Node):
    def __init__(self):
        super().__init__('service_node')
        self.srv = self.create_service(
            SetBool, 'my_service', self.handle_request)
        self.get_logger().info('Service node started!')

    def handle_request(self, request, response):
        self.get_logger().info(f'Request received: {request.data}')
        response.success = True
        response.message = f'Robot is now {"ON" if request.data else "OFF"}'
        return response

def main(args=None):
    rclpy.init(args=args)
    node = ServiceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
