#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

import numpy as np
from math import pi, sqrt

from std_msgs.msg import Float32
from std_srvs.srv import Empty
from geometry_msgs.msg import Vector3, Point, PoseStamped, TwistStamped, PointStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from ros2_px4_tracking.srv import PIDGains

class OffboardControlNode(Node):
    def __init__(self):
        super().__init__('offboard_control_node')

        # Parameters
        self.declare_parameter('horizontal_controller/kP', 1.5)
        self.declare_parameter('horizontal_controller/kI', 0.01)
        self.declare_parameter('vertical_controller/kP', 2.0)
        self.declare_parameter('vertical_controller/kI', 0.01)
        self.declare_parameter('horizontal_controller/vMAX', 1.0)
        self.declare_parameter('vertical_controller/vUpMAX', 1.0)
        self.declare_parameter('vertical_controller/vDownMAX', 0.5)

        self.kP_xy_ = self.get_parameter('horizontal_controller/kP').value
        self.kI_xy_ = self.get_parameter('horizontal_controller/kI').value
        self.kP_z_ = self.get_parameter('vertical_controller/kP').value
        self.kI_z_ = self.get_parameter('vertical_controller/kI').value
        self.vXYMAX_ = self.get_parameter('horizontal_controller/vMAX').value
        self.vUpMAX_ = self.get_parameter('vertical_controller/vUpMAX').value
        self.vDownMAX_ = self.get_parameter('vertical_controller/vDownMAX').value

        # Controller state
        self.ex_ = 0.0
        self.ey_ = 0.0
        self.ez_ = 0.0
        self.ex_int_ = 0.0
        self.ey_int_ = 0.0
        self.ez_int_ = 0.0

        self.body_vx_cmd_ = 0.0
        self.body_vy_cmd_ = 0.0
        self.body_vz_cmd_ = 0.0

        self.engaged_ = False

        # Commander state
        self.setpoint_ = PositionTarget()
        self.setBodyVelMask()
        self.vel_setpoint_ = Vector3()
        self.pos_setpoint_ = Point()
        self.local_vel_ = TwistStamped()
        self.body_vel_ = TwistStamped()
        self.yaw_setpoint_ = 0.0
        self.drone_pos_ = Point()

        # Tracker state
        self.local_xSp_  = 0.0
        self.local_ySp_  = 0.0
        self.local_zSp_  = 0.0
        self.relative_xSp_  = 0.0
        self.relative_ySp_  = 0.0
        self.relative_zSp_  = 0.0
        self.local_tracking_ = None

        # QoS
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Publishers
        self.setpoint_pub_ = self.create_publisher(PositionTarget, 'mavros/setpoint_raw/local', 10)
        self.bodyVel_err_pub_ = self.create_publisher(PointStamped, 'analysis/body_vel_err', 10)
        self.localVel_err_pub_ = self.create_publisher(PointStamped, 'analysis/local_vel_err', 10)
        self.localPos_err_pub_ = self.create_publisher(PointStamped, 'analysis/local_pos_err', 10)
        self.relativePos_err_pub_ = self.create_publisher(PointStamped, 'analysis/relative_pos_err', 10)

        # Subscribers
        self.create_subscription(State, 'mavros/state', self.cbFCUstate, qos_profile)
        self.create_subscription(Float32, 'setpoint/yaw_deg', self.yawSpCallback, 10)
        self.create_subscription(PoseStamped, 'mavros/local_position/pose', self.dronePosCallback, qos_profile)
        self.create_subscription(TwistStamped, 'mavros/local_position/velocity_body', self.bodyVelCallback, qos_profile)
        self.create_subscription(TwistStamped, 'mavros/local_position/velocity_local', self.localVelCallback, qos_profile)
        self.create_subscription(Point, 'setpoint/local_pos', self.localPosSpCallback, 10)
        self.create_subscription(Point, 'setpoint/relative_pos', self.relativePosSpCallback, 10)

        # Services
        self.create_service(PIDGains, 'horizontal_controller/pid_gains', self.setHorizontalPIDCallback)
        self.create_service(PIDGains, 'vertical_controller/pid_gains', self.setVerticalPIDCallback)
        self.create_service(Empty, 'arm_and_offboard', self.armAndOffboard)
        self.create_service(Empty, 'auto_land', self.autoLand)

        # Clients
        self.arming_client = self.create_client(CommandBool, 'mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, 'mavros/set_mode')

        # Timer
        self.timer = self.create_timer(0.05, self.control_loop) # 20Hz

    def setArm(self, arm):
        if not self.arming_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('arming service not available')
            return
        req = CommandBool.Request()
        req.value = arm
        self.arming_client.call_async(req)

    def setMode(self, mode):
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('set_mode service not available')
            return
        req = SetMode.Request()
        req.custom_mode = mode
        self.set_mode_client.call_async(req)

    def setHorizontalPIDCallback(self, req, response):
        if req.p < 0. or req.i < 0.0:
            self.get_logger().error("Can not set negative PID gains.")
            return response

        self.kP_xy_ = req.p
        self.kI_xy_ = req.i
        self.get_logger().info(f"Horizontal controller gains are set to P={self.kP_xy_} I={self.kI_xy_}")
        return response

    def setVerticalPIDCallback(self, req, response):
        if req.p < 0. or req.i < 0.0:
            self.get_logger().error("Can not set negative PID gains.")
            return response

        self.kP_z_ = req.p
        self.kI_z_ = req.i
        self.get_logger().info(f"Vertical controller gains are set to P={self.kP_z_} I={self.kI_z_}")
        return response

    def cbFCUstate(self, msg):
        if msg.armed and msg.mode == 'OFFBOARD' :
            self.engaged_ = True
        else:
            self.engaged_ = False

    def resetIntegrators(self):
        self.ex_int_ = 0.
        self.ey_int_ = 0.
        self.ez_int_ = 0.

    def computeVelSetpoint(self):
        # Compute commands
        self.body_vx_cmd_ = self.kP_xy_*self.ex_ + self.kI_xy_*self.ex_int_
        self.body_vy_cmd_ = self.kP_xy_*self.ey_ + self.kI_xy_*self.ey_int_
        self.body_vz_cmd_ = self.kP_z_*self.ez_ + self.kI_z_*self.ez_int_

        # Horizontal velocity constraints
        vel_magnitude = sqrt(self.body_vx_cmd_**2 + self.body_vy_cmd_**2)
        if vel_magnitude > self.vXYMAX_ : # anti-windup scaling      
            scale = self.vXYMAX_/vel_magnitude
            self.body_vx_cmd_ = self.body_vx_cmd_*scale
            self.body_vy_cmd_ = self.body_vy_cmd_*scale
        else:
            if self.engaged_: # if armed & offboard
                self.ex_int_ = self.ex_int_ + self.ex_ 
                self.ey_int_ = self.ey_int_ + self.ey_

        # Vertical velocity constraints
        if self.body_vz_cmd_ > self.vUpMAX_ : # anti-windup scaling      
            self.body_vz_cmd_ = self.vUpMAX_
        elif self.body_vz_cmd_ < -self.vDownMAX_:
            self.body_vz_cmd_ = -self.vDownMAX_
        else:
            if self.engaged_: # if armed & offboard
                self.ez_int_ = self.ez_int_ + self.ez_ 

        return self.body_vx_cmd_, self.body_vy_cmd_, self.body_vz_cmd_

    def bodyVelCallback(self, msg):
        self.body_vel_ = msg

    def localVelCallback(self, msg):
        self.local_vel_ = msg

    def autoLand(self, req, response):
        self.setMode('AUTO.LAND')
        return response

    def armAndOffboard(self, req, response):
        self.setArm(True)
        self.setMode('OFFBOARD')
        return response

    def dronePosCallback(self, msg):
        self.drone_pos_.x = msg.pose.position.x
        self.drone_pos_.y = msg.pose.position.y
        self.drone_pos_.z = msg.pose.position.z

    def yawSpCallback(self, msg):
        self.yaw_setpoint_ = msg.data

    def localPosSpCallback(self, msg):
        self.local_xSp_ = msg.x
        self.local_ySp_ = msg.y
        self.local_zSp_ = msg.z

        if not self.local_tracking_ or self.local_tracking_ is None:
            self.resetIntegrators()
            self.local_tracking_ = True

    def relativePosSpCallback(self, msg):
        self.relative_xSp_ = msg.x
        self.relative_ySp_ = msg.y
        self.relative_zSp_ = msg.z

        if self.local_tracking_ or self.local_tracking_ is None:
            self.resetIntegrators()
            self.local_tracking_ = False

    def setLocalPositionMask(self):
        self.setpoint_.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        self.setpoint_.type_mask = PositionTarget.IGNORE_VX + PositionTarget.IGNORE_VY + PositionTarget.IGNORE_VZ + \
                                    PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY + PositionTarget.IGNORE_AFZ + \
                                    PositionTarget.IGNORE_YAW_RATE

    def setBodyVelMask(self):
        self.setpoint_.coordinate_frame = PositionTarget.FRAME_BODY_NED
        self.setpoint_.type_mask = PositionTarget.IGNORE_PX + PositionTarget.IGNORE_PY + PositionTarget.IGNORE_PZ + \
                                    PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY + PositionTarget.IGNORE_AFZ + \
                                    PositionTarget.IGNORE_YAW_RATE

    def setLocalVelMask(self):
        self.setpoint_.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        self.setpoint_.type_mask = PositionTarget.IGNORE_PX + PositionTarget.IGNORE_PY + PositionTarget.IGNORE_PZ + \
                                    PositionTarget.IGNORE_AFX + PositionTarget.IGNORE_AFY + PositionTarget.IGNORE_AFZ + \
                                    PositionTarget.IGNORE_YAW_RATE

    def publishSetpoint(self):
        self.setpoint_.header.stamp = self.get_clock().now().to_msg()

        self.setpoint_.position.x = self.pos_setpoint_.x
        self.setpoint_.position.y = self.pos_setpoint_.y
        self.setpoint_.position.z = self.pos_setpoint_.z

        self.setpoint_.velocity.x = self.vel_setpoint_.x
        self.setpoint_.velocity.y = self.vel_setpoint_.y
        self.setpoint_.velocity.z = self.vel_setpoint_.z

        self.setpoint_.yaw = self.yaw_setpoint_ * pi / 180. 

        self.setpoint_pub_.publish(self.setpoint_)

    def publishErrorSignals(self):
        # Local velocity errors
        localVelErr_msg = PointStamped()
        localVelErr_msg.header.stamp = self.get_clock().now().to_msg()
        localVelErr_msg.point.x = self.setpoint_.velocity.x - self.local_vel_.twist.linear.x
        localVelErr_msg.point.y = self.setpoint_.velocity.y - self.local_vel_.twist.linear.y
        localVelErr_msg.point.z = self.setpoint_.velocity.z - self.local_vel_.twist.linear.z
        self.localVel_err_pub_.publish(localVelErr_msg)

        # Body velocity errors
        bodyVelErr_msg = PointStamped()
        bodyVelErr_msg.header.stamp = self.get_clock().now().to_msg()
        bodyVelErr_msg.point.x = self.setpoint_.velocity.x - (-self.body_vel_.twist.linear.y)
        bodyVelErr_msg.point.y = self.setpoint_.velocity.y - self.body_vel_.twist.linear.x
        bodyVelErr_msg.point.z = self.setpoint_.velocity.z - self.body_vel_.twist.linear.z
        self.bodyVel_err_pub_.publish(bodyVelErr_msg)

        # Local position errors
        localPosErr_msg = PointStamped()
        localPosErr_msg.header.stamp = self.get_clock().now().to_msg()
        localPosErr_msg.point.x = self.local_xSp_ - self.drone_pos_.x
        localPosErr_msg.point.y = self.local_ySp_ - self.drone_pos_.y
        localPosErr_msg.point.z = self.local_zSp_ - self.drone_pos_.z
        self.localPos_err_pub_.publish(localPosErr_msg)

        # Relative position errors
        relPosErr_msg = PointStamped()
        relPosErr_msg.header.stamp = self.get_clock().now().to_msg()
        relPosErr_msg.point.x = self.relative_xSp_
        relPosErr_msg.point.y = self.relative_ySp_
        relPosErr_msg.point.z = self.relative_zSp_
        self.relativePos_err_pub_.publish(relPosErr_msg)

    def control_loop(self):
        if self.local_tracking_:
            self.ex_ = self.local_xSp_ - self.drone_pos_.x
            self.ey_ = self.local_ySp_ - self.drone_pos_.y
            self.ez_ = self.local_zSp_ - self.drone_pos_.z
            self.setLocalVelMask()
        else: # relative tracking
            self.ex_ = self.relative_xSp_
            self.ey_ = self.relative_ySp_
            self.ez_ = self.relative_zSp_
            self.setBodyVelMask()

        self.vel_setpoint_.x, self.vel_setpoint_.y, self.vel_setpoint_.z = self.computeVelSetpoint()
        self.publishSetpoint()
        self.publishErrorSignals()

def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()