#!/usr/bin/env python3
"""手势控制 Go2：MediaPipe 识别狗前置相机画面里的手势 → 发布 /api/sport/request。

帧来源（默认狗的相机，不用电脑摄像头）：
  - source=robot（默认）：内置 DDS 取帧——按 request_fps 向 /api/videohub/request
    发 1001(GetImageSample)，从 /api/videohub/response 收 JPEG。
    与 streaming/record 包同一套 videohub 协议，独立可用，不需要其他节点
  - source=topic：订阅 streaming_node 发布的 /go2/camera/image/compressed，
    避免重复请求 videohub（若 streaming_node 已在跑，建议用这个）
  - source=local：本机摄像头 /dev/videoN（调试用）

  - 伸一根手指      → api_id 1009（Sit 坐下）
  - 五指张开（手掌）→ api_id 1010（RiseSit 起立）
  - 其他姿势/无手   → 不发指令

防误触发三道闸（安全第一）：
  1. 边沿触发：只在"姿势状态切换"那一次发布，保持姿势不重复发；
     手离开画面后复位状态，才允许再次触发同一手势
  2. 连续 confirm_frames 帧（默认 5 帧）同一姿势才确认切换
  3. 触发后 cooldown（默认 2s）静默，给狗留动作时间，吃掉收手的误识别帧

启动（需 source 工作区 + 真机网络环境）：
    source ~/unitree_ros2/setup.sh
    ros2 launch hand hand.launch.py                # 默认用狗的相机
    ros2 launch hand hand.launch.py dry_run:=true # 演练：只识别不发布
    ros2 launch hand hand.launch.py source:=topic # 复用 streaming_node 的话题
    ros2 launch hand hand.launch.py source:=local camera_index:=0  # 电脑摄像头调试
"""

import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import CompressedImage
from unitree_api.msg import Request, Response

API_SPORT_SIT = 1009       # ROBOT_SPORT_API_ID_SIT
API_SPORT_RISE_SIT = 1010  # ROBOT_SPORT_API_RISE_SIT
API_VIDEO_GET_IMAGE_SAMPLE = 1001

GESTURE_SIT = 'one'    # 伸一根食指 → 坐下
GESTURE_STAND = 'open'  # 五指张开 → 起立


def detect_gesture(landmarks) -> str:
    """根据 21 个手部关键点判断姿势：one（伸食指）/ open（张开手掌）/ None。

    原理：指尖到掌心(9)距离 / 手掌基准长度(0↔9) 的比值，对镜头远近不敏感。
    实测分层（镜头前 0.5~1m）：弯曲手指 ≈ 0.39~0.61，伸直手指 ≈ 0.82~1.11，
    中间地带空置 → 阈值取 0.75。拇指方向因人而异且检测不稳，不参与判断。
    恰好 1 根伸直 → one（食指姿势），>= 3 根伸直 → open。
    2 根伸直视为过渡/斜手，不识别，避免相邻手势间误触发。
    """
    finger_tips = (8, 12, 16, 20)  # 食指~小指指尖
    wrist = landmarks[0]
    palm = landmarks[9]  # 中指指根附近，代表掌心

    def dist(a, b):
        return ((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2) ** 0.5

    palm_size = dist(wrist, palm) + 1e-6  # 手掌基准长度
    extended = sum(
        1 for tip_id in finger_tips
        if dist(landmarks[tip_id], palm) > 0.75 * palm_size)
    if extended >= 3:
        return GESTURE_STAND
    if extended == 1:
        return GESTURE_SIT
    return None


class HandNode(Node):

    def __init__(self, dry_run=False):
        super().__init__('hand_node')
        self.declare_parameter('source', 'robot')   # robot / topic / local
        self.declare_parameter('camera_index', 0)   # local 模式的摄像头编号
        self.declare_parameter('topic', '/go2/camera/image/compressed')
        self.declare_parameter('request_fps', 10.0)  # robot 模式的取帧频率
        self.declare_parameter('confirm_frames', 5)  # 连续 N 帧确认姿势
        self.declare_parameter('cooldown', 2.0)      # 触发后静默秒数
        self.declare_parameter('min_detection_confidence', 0.6)
        self.declare_parameter('dry_run', dry_run)

        self.source = str(self.get_parameter('source').value)
        self.topic = str(self.get_parameter('topic').value)
        self.request_fps = float(self.get_parameter('request_fps').value)
        self.confirm_n = int(self.get_parameter('confirm_frames').value)
        self.cooldown = float(self.get_parameter('cooldown').value)
        conf = float(self.get_parameter('min_detection_confidence').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.pub = self.create_publisher(
            Request, '/api/sport/request',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            min_detection_confidence=conf,
            min_tracking_confidence=conf)

        # 状态机：unknown → one/open，边沿触发只发一次
        self._state = None      # 当前确认的姿势
        self._pending = None    # 候选姿势
        self._pending_n = 0     # 候选连续帧数
        self._last_trigger = 0.0
        self._frames = 0         # 已处理帧数（诊断日志用）
        self._cap = None
        self._last_image = None  # topic 模式缓存最新一帧

        src_desc = {'robot': '狗相机（DDS videohub 取帧）',
                    'topic': f'话题 {self.topic}',
                    'local': f'本机摄像头 {self.get_parameter("camera_index").value}'}[self.source]
        self.get_logger().info(
            f'手势控制就绪（帧来源：{src_desc}）：'
            '伸一根手指→坐下(1009)，张开手掌→起立(1010)'
            + ('【dry-run 演练模式，不发布】' if self.dry_run else ''))

    # ---------- 帧来源初始化 ----------
    def _setup_source(self):
        if self.source == 'robot':
            # 与 streaming 包相同的 videohub 协议：请求 1001 收 JPEG
            qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
            self.pub_frame_req = self.create_publisher(
                Request, '/api/videohub/request', qos)
            self.sub_frame_resp = self.create_subscription(
                Response, '/api/videohub/response', self._on_frame_resp, qos)
            req = Request()
            req.header.identity.api_id = API_VIDEO_GET_IMAGE_SAMPLE
            req.header.lease.id = 0
            req.header.policy.noreply = False
            self._frame_req = req
            self._seq = 1
            self._request_timer = self.create_timer(
                1.0 / self.request_fps, self._request_frame)
        elif self.source == 'topic':
            self.create_subscription(
                CompressedImage, self.topic, self._on_compressed,
                QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST, depth=1))
        elif self.source == 'local':
            self._cap = cv2.VideoCapture(
                int(self.get_parameter('camera_index').value))
            if not self._cap.isOpened():
                self.get_logger().error('本机摄像头打开失败')
                return False
        return True

    # ---------- 主循环 ----------
    def run(self):
        if not self._setup_source():
            return
        # robot/topic 模式：帧由回调送来，这里只需 spin 处理回调 + 节流诊断日志
        try:
            while rclpy.ok():
                if self.source == 'local':
                    ok, frame = self._cap.read()
                    if not ok:
                        self.get_logger().warn('取帧失败，退出')
                        break
                    self._process_frame(frame)
                else:
                    rclpy.spin_once(self, timeout_sec=0.2)
                self._maybe_log_stats()
        except KeyboardInterrupt:
            pass
        finally:
            if self._cap is not None:
                self._cap.release()
            self.hands.close()

    def _request_frame(self):
        self._frame_req.header.identity.id = self._seq
        self.pub_frame_req.publish(self._frame_req)
        self._seq += 1

    def _on_frame_resp(self, msg: Response):
        data = bytes(msg.binary)
        if not data or data[:2] != b'\xff\xd8':
            return
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if frame is not None:
            self._process_frame(frame)

    def _on_compressed(self, msg: CompressedImage):
        frame = cv2.imdecode(
            np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is not None:
            self._process_frame(frame)

    # ---------- 识别 + 状态机 ----------
    def _process_frame(self, frame):
        self._frames += 1
        result = self.hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        gesture = None
        if result.multi_hand_landmarks:
            gesture = detect_gesture(
                result.multi_hand_landmarks[0].landmark)
        self._update(gesture)

    def _update(self, gesture):
        """去抖 + 状态机：确认姿势切换时发布一次对应指令。"""
        now = time.monotonic()
        if now - self._last_trigger < self.cooldown:
            return
        if gesture is None:
            # 手离开画面：清空候选并复位状态，允许再次触发同一手势
            self._pending, self._pending_n = None, 0
            self._state = None
            return
        if gesture == self._state:
            # 姿势没变化：不重复触发
            self._pending, self._pending_n = None, 0
            return
        # gesture 有效且不同于当前状态 → 累计确认
        if gesture == self._pending:
            self._pending_n += 1
        else:
            self._pending, self._pending_n = gesture, 1
        if self._pending_n < self.confirm_n:
            return
        # 确认切换：边沿触发一次
        self._state = gesture
        self._pending, self._pending_n = None, 0
        self._last_trigger = now
        if gesture == GESTURE_SIT:
            self._publish_skill(API_SPORT_SIT, '伸一根手指 → 坐下')
        elif gesture == GESTURE_STAND:
            self._publish_skill(API_SPORT_RISE_SIT, '张开手掌 → 起立')

    def _maybe_log_stats(self):
        if self._frames and self._frames % 150 == 0:
            self.get_logger().info(
                f'已处理 {self._frames} 帧，等待手势…')

    def _publish_skill(self, api_id, desc):
        """一次性技能指令：api_id + 空 parameter，noreply，不等待响应。"""
        req = Request()
        req.header.identity.api_id = api_id
        req.header.identity.id = 0
        req.header.lease.id = 0
        req.header.policy.noreply = True
        req.parameter = '{}'
        if self.dry_run:
            self.get_logger().warn(f'[演练] {desc}（不发布）')
            return
        self.pub.publish(req)
        self.get_logger().info(desc)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HandNode()
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
