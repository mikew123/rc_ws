#!/usr/bin/env python3
"""Robocolumbus25 cmd_vel_test node.
    Creates a movement test pattern to debug issues in the 
    wheel controller - odom - imu
    feedback loop
"""

import rclpy
import time
import math

from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdVelTestNode(Node):

    smTimerRateHz:float = 10.0
    smTimeOut:float = 0.0
    smState:int = 0
    smStateLast:int = -1

    def __init__(self):
        super().__init__('cmd_vel_test_node')

        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        self.sm_timer = self.create_timer((1.0/self.smTimerRateHz), self.sm_timer_callback)

        self.get_logger().info("cmd_vel_test Node Started")
        time.sleep(1)

    def sm_timer_callback(self) -> None :
        # self.starPattern()
        self.hcirPattern()

    def starPattern(self) -> None :      
        curTime = time.monotonic()

        stateChange:bool = self.smState != self.smStateLast
        self.smStateLast = self.smState

        linearX = 0.0
        angularZ = 0.0

        if self.smState == 0 :
            if stateChange :
                self.smTimeOut = curTime + 1.0
            linearX = 0.0
            angularZ = 0.0
            if curTime >= self.smTimeOut :
                self.smState = 1

        elif self.smState == 1 :
            if stateChange :
                self.smTimeOut = curTime + 4.0
            linearX = 0.125
            angularZ = linearX*0.5
            if curTime >= self.smTimeOut : 
                self.smState = 2

        elif self.smState == 2 :
            if stateChange :
                self.smTimeOut = curTime + 1.0
            linearX = 0.0
            angularZ = 0.0
            if curTime >= self.smTimeOut :
                self.smState = 3

        elif self.smState == 3 :
            if stateChange :
                self.smTimeOut = curTime + 4.0
            linearX = -0.125
            angularZ = -linearX*0.5
            if curTime >= self.smTimeOut :
                self.smState = 0

        cmd_vel = Twist()
        cmd_vel.linear.x = linearX
        cmd_vel.angular.z = angularZ
        self.cmd_vel_publisher.publish(cmd_vel)

    def hcirPattern(self) -> None :      
        curTime = time.monotonic()

        stateChange:bool = self.smState != self.smStateLast
        self.smStateLast = self.smState

        linearX = 0.0
        angularZ = 0.0

        radius = 1.5
        hcir = math.pi*radius /2 ### reduce for initial test
        linx = 0.25
        T = hcir/linx
        angz = (hcir/radius)/T

        if self.smState == 0 :
            if stateChange :
                self.smTimeOut = curTime + 1.0
            linearX = 0.0
            angularZ = 0.0
            if curTime >= self.smTimeOut :
                self.smState = 1

        elif self.smState == 1 :
            if stateChange :
                self.smTimeOut = curTime + T
            linearX = linx
            angularZ = angz
            if curTime >= self.smTimeOut : 
                self.smState = 2

        elif self.smState == 2 :
            if stateChange :
                self.smTimeOut = curTime + 1.0
            linearX = 0.0
            angularZ = 0.0
            if curTime >= self.smTimeOut :
                self.smState = 3

        elif self.smState == 3 :
            if stateChange :
                self.smTimeOut = curTime + T
            linearX = -linx
            angularZ = -angz
            if curTime >= self.smTimeOut :
                self.smState = 0

        cmd_vel = Twist()
        cmd_vel.linear.x = linearX
        cmd_vel.angular.z = angularZ
        self.cmd_vel_publisher.publish(cmd_vel)

        # self.get_logger().info(f"{cmd_vel.linear.x=} {cmd_vel.angular.z}")

def main(args=None):
    rclpy.init(args=args)

    node = CmdVelTestNode()

    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
