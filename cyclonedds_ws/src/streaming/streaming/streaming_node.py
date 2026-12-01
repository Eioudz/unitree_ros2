#!/usr/bin/env python3
"""Go2 前置相机实时预览：DDS video 服务取 JPEG 帧。

  - 发布 /go2/camera/image/compressed (sensor_msgs/CompressedImage)
  - publish_raw=true 时额外发布解码后的 /go2/camera/image (sensor_msgs/Image)，
    供 RViz 的 Image 面板直接显示（RViz 的 Image 插件不支持压缩传输）。
    RViz 的 Image 显示会做 TF 过滤，所以 raw 帧带 frame_id（默认 front_camera，
    与 go2 URDF 的相机 link 同名），否则消息会被静默丢弃。
    raw 帧 1080p bgr8 约 6 MB，按 raw_fps 限频发布，避免拖慢取帧
  - 内置 HTTP MJPEG 服务器，浏览器打开 http://<本机IP>:8080/ 实时看画面
  - ros2 topic 查看：rqt_image_view 选 /go2/camera/image/compressed
"""

import socket
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image
from unitree_api.msg import Request, Response

API_VIDEO_GET_IMAGE_SAMPLE = 1001


class StreamingNode(Node):

    def __init__(self):
        super().__init__('streaming_node')
        self.declare_parameter('request_fps', 10.0)
        self.declare_parameter('http_port', 8080)
        self.declare_parameter('topic', '/go2/camera/image/compressed')
        self.declare_parameter('publish_raw', False)
        self.declare_parameter('raw_fps', 10.0)
        self.declare_parameter('raw_width', 640)
        self.declare_parameter('raw_frame_id', 'front_camera')
        self.request_fps = float(self.get_parameter('request_fps').value)
        self.http_port = int(self.get_parameter('http_port').value)
        topic = self.get_parameter('topic').value
        self.publish_raw = bool(self.get_parameter('publish_raw').value)
        self.raw_fps = float(self.get_parameter('raw_fps').value)
        self.raw_width = int(self.get_parameter('raw_width').value)
        self.raw_frame_id = self.get_parameter('raw_frame_id').value

        self.pub_frame = self.create_publisher(CompressedImage, topic, 10)
        self.pub_raw = None
        if self.publish_raw:
            raw_topic = topic[:-len('/compressed')] if topic.endswith('/compressed') else topic
            # raw 帧体积大，用 best-effort + 只留最新一帧，避免拖慢取帧
            raw_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST, depth=1)
            self.pub_raw = self.create_publisher(Image, raw_topic, raw_qos)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pub_request = self.create_publisher(Request, '/api/videohub/request', qos)
        self.sub_response = self.create_subscription(
            Response, '/api/videohub/response', self.on_response, qos)

        req = Request()
        req.header.identity.api_id = API_VIDEO_GET_IMAGE_SAMPLE
        req.header.lease.id = 0
        req.header.policy.noreply = False
        self._req = req

        # 最新一帧 + 观看者（HTTP 连接）
        self._lock = threading.Lock()
        self._latest = None
        self._seq = 1
        self._viewers = {}  # id -> callable(bytes)
        self._last_raw = 0.0

        self._request_timer = self.create_timer(1.0 / self.request_fps, self._request_frame)
        if self.pub_raw is not None:
            self._raw_timer = self.create_timer(1.0 / self.raw_fps, self._publish_raw)
        self._start_http()

        self._log_timer = self.create_timer(5.0, self._log_stats)
        self._frames = 0
        self._last_report = (0, time.monotonic())

        self.get_logger().info(
            f'预览：http://{self._lan_ip()}:{self.http_port}/  '
            f'话题：{topic}（{self.request_fps:g} fps 请求）'
            + ('，同时发布 raw Image 供 RViz 显示' if self.publish_raw else ''))

    # ---------- 取帧 ----------
    def _request_frame(self):
        self._req.header.identity.id = self._seq
        self.pub_request.publish(self._req)
        self._seq += 1

    def on_response(self, msg: Response):
        data = bytes(msg.binary)
        if not data or data[:2] != b'\xff\xd8':
            return
        now = time.time()
        stamp = self.get_clock().now().to_msg()

        frame = CompressedImage()
        frame.header.stamp = stamp
        frame.header.frame_id = self.raw_frame_id
        frame.format = 'jpeg'
        frame.data = data
        self.pub_frame.publish(frame)

        self._frames += 1
        with self._lock:
            self._latest = (data, stamp, now)
            viewers = list(self._viewers.values())
        for send in viewers:
            send(data)

    def _publish_raw(self):
        """把最新一帧 JPEG 解码成 raw Image 发给 RViz（限频，避免拖慢取帧）。"""
        with self._lock:
            latest = self._latest
        if latest is None:
            return
        data, stamp, _ = latest
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if self.raw_width and img.shape[1] > self.raw_width:
            scale = self.raw_width / img.shape[1]
            img = cv2.resize(
                img, (self.raw_width, int(round(img.shape[0] * scale))),
                interpolation=cv2.INTER_AREA)
        raw = Image()
        raw.header.stamp = stamp
        raw.header.frame_id = self.raw_frame_id
        raw.height, raw.width = img.shape[:2]
        raw.encoding = 'bgr8'
        raw.is_bigendian = 0
        raw.step = raw.width * 3
        raw.data = img.tobytes()
        self.pub_raw.publish(raw)

    def _log_stats(self):
        prev, t0 = self._last_report
        rate = (self._frames - prev) / max(time.monotonic() - t0, 1e-3)
        self._last_report = (self._frames, time.monotonic())
        with self._lock:
            n = len(self._viewers)
        self.get_logger().info(f'{rate:.1f} fps，HTTP 观看者 {n} 人')

    # ---------- HTTP MJPEG ----------
    @staticmethod
    def _lan_ip():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect(('8.8.8.8', 80))
            return sock.getsockname()[0]
        except OSError:
            return '127.0.0.1'
        finally:
            sock.close()

    def _start_http(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('', self.http_port))
        server.listen(8)
        server.settimeout(1.0)
        self._server = server
        self._running = True
        threading.Thread(target=self._http_loop, daemon=True).start()

    def _http_loop(self):
        while self._running:
            try:
                conn, _addr = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    PAGE = (b'<!doctype html><html><head><title>Go2</title></head>'
            b'<body style="margin:0;background:#111;display:flex;align-items:center;'
            b'justify-content:center;height:100vh">'
            b'<img src="/stream.mjpg" style="max-width:100%;max-height:100%">'
            b'</body></html>')

    def _serve(self, conn):
        conn.settimeout(5.0)
        try:
            request = conn.recv(4096).decode(errors='replace')
            path = request.split(' ')[1] if ' ' in request else '/'
        except OSError:
            conn.close()
            return

        if path.startswith('/stream.mjpg'):
            self._serve_stream(conn)
        else:
            try:
                body = self.PAGE
                header = ('HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n'
                          'Content-Length: %d\r\nConnection: close\r\n\r\n' % len(body))
                conn.sendall(header.encode() + body)
            except OSError:
                pass
            finally:
                conn.close()

    def _serve_stream(self, conn):
        viewer_id = id(conn)

        def send_frame(data: bytes):
            try:
                conn.sendall(b'\r\n--frame\r\nContent-Type: image/jpeg\r\n'
                             b'Content-Length: %d\r\n\r\n' % len(data) + data)
            except OSError:
                raise ConnectionError

        try:
            header = ('HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; '
                      'boundary=frame\r\nConnection: close\r\n\r\n')
            conn.sendall(header.encode())
            with self._lock:
                self._viewers[viewer_id] = send_frame
            with self._lock:
                latest = self._latest
            if latest is not None:
                try:
                    send_frame(latest[0])
                except ConnectionError:
                    raise
            conn.settimeout(None)
            # 停止条件：对端断开由 send_frame 抛错触发
            while self._running:
                time.sleep(0.5)
                with self._lock:
                    ok = viewer_id in self._viewers
                if not ok:
                    break
        except (ConnectionError, OSError):
            pass
        finally:
            with self._lock:
                self._viewers.pop(viewer_id, None)
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            conn.close()

    def shutdown(self):
        self._running = False
        try:
            self._server.close()
        except OSError:
            pass
        with self._lock:
            viewers = list(self._viewers.values())
            self._viewers.clear()
        for send in viewers:
            pass  # 连接已由关闭 socket 触发断开


def main(args=None):
    rclpy.init(args=args)
    node = StreamingNode()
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
