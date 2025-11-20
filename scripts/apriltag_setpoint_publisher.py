#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from apriltag_msgs.msg import AprilTagDetectionArray

class SetpointPublisher(Node):
    def __init__(self):
        super().__init__('tag_setpoint_publisher_node')
        
        # Parameters
        self.declare_parameter('tag_id', 0)
        self.declare_parameter('drone_frame_id', 'base_link')
        self.declare_parameter('tag_frame_id', 'tag_0')
        self.declare_parameter('tags_topic', 'tag_detections')
        self.declare_parameter('setpoint_topic', 'setpoint/relative_pos')
        self.declare_parameter('alt_from_tag', 1.0)

        self.tag_id_ = self.get_parameter('tag_id').value
        self.drone_frame_id_ = self.get_parameter('drone_frame_id').value
        self.tag_frame_id_ = self.get_parameter('tag_frame_id').value
        self.tags_topic_ = self.get_parameter('tags_topic').value
        self.setpoint_topic_ = self.get_parameter('setpoint_topic').value
        self.alt_from_tag_ = self.get_parameter('alt_from_tag').value

        if self.alt_from_tag_ < 0.0 :
            self.get_logger().error("Desired altitude above tag is negative. It should be positive. Defaulting to 1.0 meter")
            self.alt_from_tag_ = 1.0

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publishers
        self.setpoint_pub_ = self.create_publisher(Point, self.setpoint_topic_, 10)
        self.pose_pub_ = self.create_publisher(PoseStamped, 'tag/pose', 10)

        # Subscribers
        self.create_subscription(PoseWithCovarianceStamped, "kf/estimate", self.kfCallback, 10)
        self.create_subscription(AprilTagDetectionArray, self.tags_topic_, self.tagsCallback, 10)

        self.get_logger().info("tag_setpoint_publisher_node is started")

    def kfCallback(self, msg):
        ex = msg.pose.pose.position.x
        ey = msg.pose.pose.position.y
        ez = msg.pose.pose.position.z + self.alt_from_tag_
        sp_msg = Point()
        sp_msg.x = ex
        sp_msg.y = ey
        sp_msg.z = ez
        self.setpoint_pub_.publish(sp_msg)

    def tagsCallback(self, msg):
        valid = False
        trans = None
        rot = None
        
        if len(msg.detections) > 0: 
            for tag in msg.detections: 
                if tag.id[0] == self.tag_id_: 
                    try:
                        t = self.tf_buffer.lookup_transform(
                            self.drone_frame_id_,
                            self.tag_frame_id_,
                            rclpy.time.Time())
                        trans = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
                        rot = [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]
                        valid = True
                    except TransformException as ex:
                        self.get_logger().warn(f"No valid TF for the required tag {self.tag_id_}: {ex}")
                        return

        if valid: 
            pose_msg = PoseStamped()
            pose_msg.header.frame_id = self.drone_frame_id_
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.pose.position.x = trans[0]
            pose_msg.pose.position.y = trans[1]
            pose_msg.pose.position.z = trans[2]
            pose_msg.pose.orientation.x = rot[0]
            pose_msg.pose.orientation.y = rot[1]
            pose_msg.pose.orientation.z = rot[2]
            pose_msg.pose.orientation.w = rot[3]
            self.pose_pub_.publish(pose_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SetpointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()