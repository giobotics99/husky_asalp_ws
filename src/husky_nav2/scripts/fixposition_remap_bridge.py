#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

# ros2 run husky_exploration fixposition_remap_bridge.py --ros-args -r __ns:=/a300_00062 -r /tf:=/a300_00062/tf -r /tf_static:=/a300_00062/tf_static
# script per rimappare il frame_id dell’odometria di fixposition, in modo da avere il tf tree tra odom e base_link

class FixpositionRemapBridge(Node):

    def __init__(self):
        super().__init__('fixposition_remap_bridge')
        
        # Sottoscrizione al topic originale del Fixposition (coordinata ENU)
        self.subscription = self.create_subscription(
            Odometry,
            '/a300_00062/sensors/ins_0/xvn/odometry_enu',
            self.odometry_callback,
            10
        )
        
        # Pubblicazione del nuovo topic con gli header corretti per Nav2
        self.publisher = self.create_publisher(
            Odometry,
            '/a300_00062/sensors/ins_0/xvn/odometry_enu_nav2',
            10
        )
        self.get_logger().info('Nodo Fixposition Semantic Remap Bridge avviato con successo.')

    def odometry_callback(self, msg):
        # Cloniamo il messaggio per non sovrascrivere la memoria originale in modo distruttivo
        nav2_msg = msg
        
        # Riscrittura semantica dei campi di riferimento secondo lo standard REP-105
        nav2_msg.header.frame_id = 'odom'
        nav2_msg.child_frame_id = 'base_link'
        
        # Ripubblicazione del messaggio modificato
        self.publisher.publish(nav2_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FixpositionRemapBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()