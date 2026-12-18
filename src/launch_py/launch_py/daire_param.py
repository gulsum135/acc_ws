import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DaireParam(Node):
    def __init__(self):
        super().__init__('daire_param')

        self.declare_parameter('speed', 1.0)
        self.declare_parameter('angular_speed', 1.0)

        self.publisher = self.create_publisher(Twist, 'turtle1/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.move_turtle)

    def move_turtle(self):
        speed = self.get_parameter('speed').value
        angular_speed = self.get_parameter('angular_speed').value

        message = Twist()
        message.linear.x = float(speed)
        message.angular.z = float(angular_speed)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = DaireParam()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
