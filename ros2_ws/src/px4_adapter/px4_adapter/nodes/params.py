"""
Config dataclasses as ROS parameters.
Every field of a config becomes a parameter. The dataclass default will be the params default,
--> Launch file can override any of them.
"""

from dataclasses import fields
from typing import TypeVar

from rclpy.node import Node

#placeholder (return type will be whichever config class is passed in below)
ConfigT = TypeVar("ConfigT")


def declare_config(node: Node, prefix: str, config_class: type[ConfigT]) -> ConfigT:
    """Declare one ROS parameter per field of config_class and build the config from them."""
    values = {}
    for field in fields(config_class):
        name = f"{prefix}.{field.name}"
        node.declare_parameter(name, field.default)
        values[field.name] = node.get_parameter(name).value

    config = config_class(**values)
    node.get_logger().info(f"{prefix}: {config}")
    return config
