"""Print fleet assembly state from a sourced ROS 2 installation."""


def main():
    import rclpy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("smores_monitor")
    node.create_subscription(String,"/smores/fleet/assembly_state",lambda msg: print(msg.data),10)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
