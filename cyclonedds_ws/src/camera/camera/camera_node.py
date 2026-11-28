#!/usr/bin/env python3
"""o2 主控在域 0 提供 DDS 视频服务（服务名 videohub）
  请求 /api/videohub/request  (unitree_api/Request, api_id=1001, GetImageSample)
  应答 /api/videohub/response (unitree_api/Response, JPEG 在 binary 字段)
"""

import os
import queue
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from unitree_api.msg import Request, Response

API_VIDEO_GET_IMAGE_SAMPLE = 1001


class CameraSnapNode(Node):

    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('frame_id', 'front_camera')
        self.declare_parameter('save_dir', '~/go2_frames')
        self.declare_parameter('video_dir', '~/go2_videos')
        self.declare_parameter('video_fps', 10.0)
        self.frame_id = self.get_parameter('frame_id').value
        self.save_dir = os.path.expanduser(self.get_parameter('save_dir').value)
        self.video_dir = os.path.expanduser(self.get_parameter('video_dir').value)
        self.video_fps = float(self.get_parameter('video_fps').value)
        os.makedirs(self.save_dir, exist_ok=True)
        os.makedirs(self.video_dir, exist_ok=True)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub_request = self.create_publisher(Request, '/api/videohub/request', qos)
        self.sub_response = self.create_subscription(
            Response, '/api/videohub/response', self.on_response, qos)

        # 请求序号 / 待应答映射，仅这两项受锁保护
        self._seq = 0
        self._waiting = {}
        self._lock = threading.Lock()

        self._saved = 0

        # 录像状态用 Event 表达，线程间无需锁
        self._recording_evt = threading.Event()
        self._video_queue = None
        self._video_path = None
        self._video_frames = 0
        self._video_thread = None
        self._request_thread = None

        self.get_logger().info(f'截图保存到 {self.save_dir}，录像保存到 {self.video_dir}')
        self.get_logger().info('回车=截图  r=开始/停止录像  q=退出')
        threading.Thread(target=self._stdin_loop, daemon=True).start()

    # ---------- 键盘 ----------
    def _stdin_loop(self):
        try:
            for line in sys.stdin:
                cmd = line.strip().lower()
                if cmd == '':
                    self._send_request('snap')
                elif cmd in ('r', 'rec'):
                    self._toggle_record()
                elif cmd in ('q', 'quit', 'exit'):
                    self.get_logger().info('退出')
                    rclpy.try_shutdown()
                    return
                else:
                    self.get_logger().info('未知命令：回车=截图 r=录像 q=退出')
        except (EOFError, OSError):
            pass

    # ---------- 请求 / 应答 ----------
    def _send_request(self, kind):
        req = Request()
        with self._lock:
            self._seq += 1
            req_id = self._seq
            self._waiting[req_id] = kind
        req.header.identity.id = req_id
        req.header.identity.api_id = API_VIDEO_GET_IMAGE_SAMPLE
        req.header.lease.id = 0
        req.header.policy.noreply = False
        req.header.policy.priority = 0
        self.pub_request.publish(req)
        if kind == 'snap':
            self.get_logger().info(f'已请求帧 #{req_id}')

    def on_response(self, msg: Response):
        req_id = msg.header.identity.id
        with self._lock:
            kind = self._waiting.pop(req_id, None)
        if kind is None:
            return

        data = bytes(msg.binary)
        if not data or data[:2] != b'\xff\xd8':
            self.get_logger().warn('忽略')
            return

        if kind == 'snap':
            self._save_jpeg(data)
        else:
            try:
                self._video_queue.put_nowait(data)
            except queue.Full:
                self.get_logger().warn('录像队列满，丢帧')

    def _save_jpeg(self, data):
        name = time.strftime('%Y%m%d_%H%M%S') + f'_{self._saved:05d}.jpg'
        path = os.path.join(self.save_dir, name)
        with open(path, 'wb') as f:
            f.write(data)
        self._saved += 1
        self.get_logger().info(f'已截图 {path}（{len(data) // 1024} KB）')

    # ---------- 录像 ----------
    def _toggle_record(self):
        if self._recording_evt.is_set():
            self._stop_record()
        else:
            self._start_record()

    def _start_record(self):
        path = os.path.join(self.video_dir,
                            'record_' + time.strftime('%Y%m%d_%H%M%S') + '.avi')
        self._video_queue = queue.Queue(maxsize=int(self.video_fps * 5))
        self._video_path = path
        self._video_frames = 0
        self._recording_evt.set()
        self._video_thread = threading.Thread(
            target=self._video_write_loop, args=(self._video_queue, path), daemon=True)
        self._video_thread.start()
        self._request_thread = threading.Thread(
            target=self._video_request_loop, daemon=True)
        self._request_thread.start()
        self.get_logger().info(f'开始录像 {path}（{self.video_fps:g} fps）')

    def _video_request_loop(self):
        period = 1.0 / self.video_fps
        while self._recording_evt.is_set():
            self._send_request('video')
            # Event.wait 在停止时立刻返回，无需等满一个 period
            self._recording_evt.wait(period)

    def _video_write_loop(self, q, path):
        writer = None
        while True:
            data = q.get()
            if data is None:
                break
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            if writer is None:
                h, w = img.shape[:2]
                writer = cv2.VideoWriter(
                    path, cv2.VideoWriter_fourcc(*'MJPG'), self.video_fps, (w, h))
            writer.write(img)
            self._video_frames += 1
        if writer is not None:
            writer.release()

    def _stop_record(self):
        # 先清标志，让请求线程和写循环自然退出
        self._recording_evt.clear()
        if self._request_thread is not None:
            self._request_thread.join(timeout=1.0)
            self._request_thread = None
        # 用 None 作为写线程退出信号
        self._video_queue.put(None)
        if self._video_thread is not None:
            self._video_thread.join(timeout=5.0)
            self._video_thread = None
        self.get_logger().info(
            f'已停止录像 {self._video_path}（{self._video_frames} 帧，'
            f'约 {self._video_frames / self.video_fps:.1f}s）')

    def shutdown(self):
        if self._recording_evt.is_set():
            self._stop_record()


def main(args=None):
    rclpy.init(args=args)
    node = CameraSnapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
