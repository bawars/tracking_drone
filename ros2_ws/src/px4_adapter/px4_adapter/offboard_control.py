import rclpy
from rclpy.node import Node

class OffboardControl(Node):

    def __init__(self):
        super().__init__('offboard_control') 

