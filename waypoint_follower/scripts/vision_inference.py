#!/usr/bin/env python3
import rospy
import rospkg
import torch
import torch.nn as nn
import cv2
import numpy as np
from torchvision import models, transforms
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion


def build_model():
    model = models.resnet18(weights=models.ResNet18_Weights.DEFAULT)
    model.conv1 = nn.Conv2d(1, 64, kernel_size=7, stride=2, padding=3, bias=False)
    model.fc = nn.Linear(model.fc.in_features, 1)
    return model


class VisionInference:
    def __init__(self):
        rospy.init_node('vision_inference')

        # ----- 경로 설정 (rospack 사용) -----
        rospack = rospkg.RosPack()
        pkg_path = rospack.get_path("waypoint_follower")
        model_path = pkg_path + "/models/pure_pursuit_model.pth"

        # ----- 웨이포인트 로드 -----
        import pandas as pd
        csv_path = pkg_path + "/data/0.csv"
        df = pd.read_csv(csv_path)
        self.waypoints = df[['x', 'y']].values

        # ----- 모델 로드 -----
        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        self.model = build_model().to(self.device)
        self.model.load_state_dict(torch.load(model_path, map_location=self.device))
        self.model.eval()
        rospy.loginfo(f"Model loaded from {model_path} on {self.device}")

        # ----- 이미지 전처리 -----
        self.transform = transforms.Compose([
            transforms.ToTensor(),                        # (H,W) → (1,H,W), 0~1
            transforms.Normalize(mean=[0.5], std=[0.5])  # -1 ~ 1 정규화
        ])

        # ----- ROS Publisher / Subscriber -----
        self.pub = rospy.Publisher('/vision_steering', Float32, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

        rospy.loginfo("VisionInference node ready.")

    # ------------------------------------------------------------------ #
    #  로컬맵 생성  (data_collector.py와 동일 로직)
    # ------------------------------------------------------------------ #
    def generate_map(self, v_x, v_y, v_yaw):
        img = np.zeros((224, 224), dtype=np.uint8)
        scale = 10  # 1m = 10px
        for wp in self.waypoints:
            dx, dy = wp[0] - v_x, wp[1] - v_y
            lx =  dx * np.cos(-v_yaw) - dy * np.sin(-v_yaw)
            ly =  dx * np.sin(-v_yaw) + dy * np.cos(-v_yaw)
            px = int(112 + ly * scale)
            py = int(200 - lx * scale)
            if 0 <= px < 224 and 0 <= py < 224:
                cv2.circle(img, (px, py), 2, 255, -1)
        return img

    # ------------------------------------------------------------------ #
    #  odom 콜백 : 맵 생성 → 추론 → 퍼블리시
    # ------------------------------------------------------------------ #
    def odom_callback(self, msg):
        # 1. 현재 위치 / 헤딩 추출
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([ori.x, ori.y, ori.z, ori.w])

        # 2. 로컬맵 이미지 생성
        local_img = self.generate_map(pos.x, pos.y, yaw)

        # 3. 전처리 → Tensor 변환
        img_tensor = self.transform(local_img)          # (1, 224, 224)
        img_tensor = img_tensor.unsqueeze(0)            # (1, 1, 224, 224)
        img_tensor = img_tensor.to(self.device)

        # 4. 모델 추론
        with torch.no_grad():
            pred = self.model(img_tensor)               # (1, 1)
            steering = pred.item()                      # float

        # 5. 결과 퍼블리시
        self.pub.publish(Float32(data=steering))
        rospy.logdebug(f"Vision steering: {steering:.4f}")


if __name__ == '__main__':
    vi = VisionInference()
    rospy.spin()