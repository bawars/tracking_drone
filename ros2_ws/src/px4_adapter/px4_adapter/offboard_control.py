import rclpy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode

class OffboardControl(Node):
    """ This node is responsible for preparing the PX4 firmware to hand over control to external machine"""

    def __init__(self):
        super().__init__('offboard_control')
        self.get_logger().info('Offboard Control process initiated')
        timer_period = 0.1
        self.create_timer(timer_period, self.send_position_cmd)
        self.offboard_mode_pub_ = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
    
    def send_position_cmd(self):

        current_time = self.get_clock().now().nanoseconds // 1000 # PX4 expects microsecond uint64
        msg = OffboardControlMode()
        msg.timestamp = current_time
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        self.offboard_mode_pub_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    offboard_control = OffboardControl()

    try:
        rclpy.spin(offboard_control)
    finally:
        offboard_control.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
