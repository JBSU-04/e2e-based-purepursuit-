#!/usr/bin/env python3
import rospy
import torch
import cv2
import numpy as np
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
# (위의 generate_map 함수 동일하게 포함)

class VisionInference:
    def __init__(self):
        rospy.init_node('vision_inference')
        self.model = torch.load("/home/jang/catkin_ws/src/waypoint_follower/models/pure_pursuit_model.pth").to('cuda') #model
        self.model.eval()
        
        self.pub = rospy.Publisher('/vision_steering', Float32, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

    def odom_callback(self, msg):
        # 1. 현재 추정 위치로 로컬 이미지 생성
        # 2. Tensor 변환 후 모델 추론
        # 3. 결과 Publish
        pass

if __name__ == '__main__':
    vi = VisionInference()
    rospy.spin()