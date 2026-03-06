#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
import pandas as pd
import rospkg
# MORAI 전용 메시지 임포트
from morai_msgs.msg import CtrlCmd
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

class DataCollector:
    def __init__(self):
        rospy.init_node('data_collector')
        rospack =  rospkg.RosPack()

        # 1. 경로 설정 (반드시 본인의 절대경로로 수정하세요!)(docker ros::pkg_path)
        self.csv_path = rospack.get_path("waypoint_follower") + "/global_path.csv"
        self.save_dir = rospack.get_path("waypoint_follower") + "/dataset/"
        self.img_dir = os.path.join(self.save_dir, "images")
        
        if not os.path.exists(self.img_dir):
            os.makedirs(self.img_dir)

        # 2. 전역 경로 로드
        df = pd.read_csv(self.csv_path)
        self.waypoints = df[['x', 'y']].values 

        self.current_steer = 0.0
        self.img_count = 0

        # 3. 토픽 구독
        # Pure Pursuit 노드가 MORAI로 쏘는 토픽 이름 (cmd_vel_msg_)
        rospy.Subscriber('/steer', Float32, self.morai_callback) 
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

        self.label_file = open(os.path.join(self.save_dir, 'labels.csv'), 'w')
        self.label_file.write("image_name,steering\n")

    def morai_callback(self, msg):
        # morai_msgs/CtrlCmd에서 steering 값을 가져옵니다.
        # 이 값은 보통 -1.0 ~ 1.0 사이의 비율이거나 라디안 값입니다.
        self.current_steer = msg.data 

    def odom_callback(self, msg):
        # 현재 위치와 헤딩(Yaw) 추출
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([ori.x, ori.y, ori.z, ori.w])

        # 로컬 지도 이미지 생성 (224x224)
        local_img = self.generate_map(pos.x, pos.y, yaw)

        # 이미지 저장 및 라벨 기록
        img_name = f"img_{self.img_count:05d}.jpg"
        cv2.imwrite(os.path.join(self.img_dir, img_name), local_img)
        self.label_file.write(f"{img_name},{self.current_steer}\n")
        
        self.img_count += 1
        if self.img_count % 100 == 0:
            rospy.loginfo(f"Data Collected: {self.img_count} | Steer: {self.current_steer:.4f}")

    def generate_map(self, v_x, v_y, v_yaw):
        img = np.zeros((224, 224), dtype=np.uint8)
        scale = 10 # 1m = 10pixel (px per m setting)
        for wp in self.waypoints:
            dx, dy = wp[0] - v_x, wp[1] - v_y
            # 차량 기준 로컬 좌표 변환
            lx = dx * np.cos(-v_yaw) - dy * np.sin(-v_yaw)
            ly = dx * np.sin(-v_yaw) + dy * np.cos(-v_yaw)
            # 이미지 좌표 (차량 하단 중앙 중심)
            px, py = int(112 + ly * scale), int(200 - lx * scale)
            if 0 <= px < 224 and 0 <= py < 224:
                cv2.circle(img, (px, py), 2, 255, -1)
        return img

    def shutdown(self):
        self.label_file.close()
        rospy.loginfo("Safe Shutdown. Dataset saved.")

if __name__ == '__main__':
    dc = DataCollector()
    rospy.on_shutdown(dc.shutdown)
    rospy.spin()