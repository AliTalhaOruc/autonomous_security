#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class DroneOdomToTF(Node):

    def __init__(self):
        # Simülasyon saatini ROS 2 tarafında zorlıyoruz
        super().__init__(
            'drone_odom_to_tf',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.subscription = self.create_subscription(
            Odometry,
            '/iris_drone/drone_odom',
            self.odom_callback,
            10
        )

        self.get_logger().info(
            'Drone odometrisi dinleniyor (Sim Time aktif): /iris_drone/drone_odom'
        )

    def odom_callback(self, msg):
        transform = TransformStamped()

        # DÜZELTME: Kendi saatimiz yerine doğrudan gelen mesajın zaman damgasını kullanıyoruz
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'iris_drone/link'

        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z

        transform.transform.rotation = msg.pose.pose.orientation

        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = DroneOdomToTF()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
