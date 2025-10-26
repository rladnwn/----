#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge, CvBridgeError

class ZigzagLaneFollower:
    def __init__(self):
        # 1. ROS 노드 초기화 및 발행자/구독자 설정
        rospy.init_node('zigzag_lane_follower', anonymous=True)
        self.bridge = CvBridge()
        
        # 카메라 이미지 토픽을 구독 (예시: /camera/rgb/image_raw, LIMO의 경우 다른 토픽일 수 있음)
        self.image_sub = rospy.Subscriber("/camera/rgb/image_rect_color", Image, self.callback) # 토픽명은 LIMO 또는 TurtleBot3 환경에 따라 다름
        
        # 로봇 속도 제어 명령을 발행 (토픽: /cmd_vel)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.twist = Twist() # 발행할 속도 메시지 객체

        rospy.loginfo("Zigzag Lane Follower Node Initialized.")
        
    def callback(self, data):
        try:
            # 2. ROS Image 메시지를 OpenCV 이미지(cv_image)로 변환
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        # 3. 이미지 처리 및 차선 인식 로직 (LKAS 개념 참고: [WeGo] LIMO 교재.pdf - 166쪽)
        
        # 3-1. 관심 영역(Region of Interest, ROI) 설정 (예: 이미지 하단)
        height, width, _ = cv_image.shape
        roi_vertices = [(0, height), (width, height), (width * 0.6, height * 0.6), (width * 0.4, height * 0.6)]
        
        # 3-2. 색상 검출 및 이진화 (Binaryzation) - 지그재그 차선 색상에 맞춤
        # 미션 #1은 차선(흰색 추정) 인지, 미션 #5는 다른색 차선 인지 요구
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        # 흰색 차선 기준 예시 (환경에 따라 튜닝 필요)
        lower_white = np.array([0, 0, 200])
        upper_white = np.array([255, 30, 255])
        mask = cv2.inRange(hsv, lower_white, upper_white)
        
        # 3-3. 차선의 중심점 계산 및 오차(Error) 계산
        # 모멘트(moments)를 이용한 차선 중심점 계산 (단순 예시)
        M = cv2.moments(mask)
        if M['m00'] > 0:
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])
            
            # 이미지 중앙을 기준으로 오차 계산
            center_x = width // 2
            error = cx - center_x
        else:
            # 차선이 감지되지 않을 경우, 이전 값 유지 또는 안전한 회전 명령
            error = 0 # 간단하게 0으로 처리, 실제로는 더 복잡한 로직 필요

        # 4. 제어 명령(속도) 결정 및 발행 (PID 제어 등 로직 필요)
        # 선형 속도 (전진 속도) 설정
        linear_vel = 0.1 # 적절한 전진 속도 (로봇 스펙에 따라 조절)
        
        # 각속도 (회전 속도) 설정 (오차에 비례하여 회전)
        # Kp는 비례 게인, 튜닝 필요
        Kp = -0.005 # 예시 값
        angular_vel = Kp * error 

        # 로봇 제약 조건 (최대/최소 속도) 적용 (LIMO 사양 참고)
        # min/max_vel_x, min/max_vel_theta 등을 고려하여 제어 명령 한계 설정 필요
        
        self.twist.linear.x = linear_vel
        self.twist.angular.z = angular_vel
        
        self.cmd_vel_pub.publish(self.twist)

        # (선택) 시각화: 처리된 이미지에 중심점 및 오차 표시 후 화면에 출력 (디버깅용)
        # cv2.circle(cv_image, (cx, cy), 20, (0, 0, 255), -1)
        # cv2.imshow("Lane Following", cv_image)
        # cv2.waitKey(1)

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        follower = ZigzagLaneFollower()
        follower.run()
    except rospy.ROSInterruptException:
        pass