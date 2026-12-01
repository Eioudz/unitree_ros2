#!/usr/bin/env python3
"""Go2 front camera: SDK frame acquisition, snapshots and MJPEG AVI recording."""

import argparse
import os
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from record.mjpeg_recorder import MjpegRecorder

MAX_JPEG_BYTES = 32 * 1024 * 1024


def default_frame_source():
    configured = os.environ.get('GO2_FRAME_SOURCE')
    if configured:
        return str(Path(configured).expanduser())
    executable = Path(sys.argv[0]).resolve().parent / 'go2_frame_source'
    if executable.is_file():
        return str(executable)
    fallback = Path.home() / 'unitree_sdk2-main/build/bin/go2_frame_source'
    return str(fallback)


class RecordNode(Node):
    def __init__(self, frame_source):
        super().__init__('record_node')
        self.declare_parameter('save_dir', '~/go2_frames')
        self.declare_parameter('video_dir', '~/go2_videos')
        self.declare_parameter('domain_id', 0)
        self.declare_parameter('network_interface', '')
        self.declare_parameter('request_timeout', 3.0)
        self.declare_parameter('request_fps', 3.0)
        self.save_dir = Path(self.get_parameter('save_dir').value).expanduser()
        self.video_dir = Path(self.get_parameter('video_dir').value).expanduser()
        self.domain_id = self.get_parameter('domain_id').value
        self.network_interface = self.get_parameter('network_interface').value
        self.request_timeout = self.get_parameter('request_timeout').value
        self.request_fps = self.get_parameter('request_fps').value
        if not 0 <= self.domain_id <= 232:
            raise ValueError('domain_id 必须在 0～232 之间')
        if self.request_timeout <= 0 or self.request_fps <= 0:
            raise ValueError('request_timeout 和 request_fps 必须大于 0')
        self.save_dir.mkdir(parents=True, exist_ok=True)
        self.video_dir.mkdir(parents=True, exist_ok=True)

        self._frame_source = str(Path(frame_source).expanduser().resolve())
        if not Path(self._frame_source).is_file():
            raise FileNotFoundError(
                f'找不到 SDK 拉流程序：{self._frame_source}。请先构建 record 包，'
                '或设置 GO2_FRAME_SOURCE。')
        self._source = None
        self._stopping = threading.Event()
        self._frame_cv = threading.Condition()
        self._latest_jpeg = None
        self._latest_stamp = None
        self._frame_count = 0
        self._last_frame_log = 0.0
        self._last_source_exit_log = 0.0
        self._source_failed = False
        self._state_lock = threading.RLock()
        self._recorder = None
        self._record_path = None
        self._record_started = None
        self._record_error = None

    def failed(self):
        return self._source_failed

    @property
    def stopping(self):
        return self._stopping.is_set()

    def start(self):
        command = [
            self._frame_source, str(self.domain_id), self.network_interface,
            str(self.request_timeout), str(1.0 / self.request_fps),
        ]
        source_env = os.environ.copy()
        # The workspace's CycloneDDS is ABI-incompatible with the SDK's bundled one.
        source_env.pop('LD_LIBRARY_PATH', None)
        try:
            self._source = subprocess.Popen(
                command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, bufsize=0, start_new_session=True,
                env=source_env)
        except OSError as exc:
            raise RuntimeError(f'无法启动 SDK 拉流程序：{exc}') from exc
        threading.Thread(target=self._read_frames, daemon=True).start()
        threading.Thread(target=self._read_source_stderr, daemon=True).start()
        self.get_logger().info(
            f'独立 SDK 拉流进程已启动（PID {self._source.pid}，DDS 域 {self.domain_id}，'
            f'网卡 {self.network_interface or "自动"}）')
        self.get_logger().info(f'截图目录：{self.save_dir}；录像目录：{self.video_dir}')
        self.get_logger().info('回车=截图  r=开始/停止录像  q=退出（Ctrl+C 也可安全停止）')

    def _read_exactly(self, size):
        chunks = []
        remaining = size
        while remaining:
            chunk = self._source.stdout.read(remaining)
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)
        return b''.join(chunks)

    def _read_frames(self):
        while not self._stopping.is_set():
            header = self._read_exactly(4)
            if header is None:
                break
            size = struct.unpack('=I', header)[0]
            if not 4 <= size <= MAX_JPEG_BYTES:
                self.get_logger().error(f'SDK 帧长度异常：{size}，停止拉流')
                break
            data = self._read_exactly(size)
            if data is None:
                break
            if data[:2] != b'\xff\xd8' or data[-2:] != b'\xff\xd9':
                self.get_logger().warn('忽略不完整 JPEG 帧')
                continue
            self._on_frame(data)
        if not self._stopping.is_set():
            self.get_logger().error('SDK 拉流进程已退出，请检查上方错误信息')
            self._source_failed = True
        self._source.stdout.close()

    def _read_source_stderr(self):
        for line in self._source.stderr:
            message = line.decode(errors='replace').rstrip()
            if message and not self._stopping.is_set():
                # Failures can repeat until the request timeout; avoid flooding rosout.
                now = time.monotonic()
                if now - self._last_source_exit_log >= 2.0:
                    self.get_logger().warn(f'SDK：{message}')
                    self._last_source_exit_log = now
        self._source.stderr.close()

    def _on_frame(self, data):
        with self._frame_cv:
            self._latest_jpeg = data
            self._latest_stamp = time.monotonic()
            self._frame_count += 1
            self._frame_cv.notify_all()
        with self._state_lock:
            recorder = self._recorder
        if recorder is not None:
            recorder.push(data)
        now = time.monotonic()
        if now - self._last_frame_log >= 5.0:
            self.get_logger().info(f'已收到 {self._frame_count} 帧，最新 JPEG {len(data) // 1024} KB')
            self._last_frame_log = now

    def _wait_for_frame(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        with self._frame_cv:
            while self._latest_jpeg is None and not self._stopping.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._frame_cv.wait(remaining)
            return self._latest_jpeg

    def snapshot(self):
        data = self._wait_for_frame()
        if data is None:
            self.get_logger().warn('尚无相机帧，未截图')
            return False
        path = self.save_dir / (time.strftime('%Y%m%d_%H%M%S_') + f'{self._frame_count:06d}.jpg')
        path.write_bytes(data)
        self.get_logger().info(f'已截图 {path}（{len(data) // 1024} KB）')
        return True

    def toggle_record(self):
        with self._state_lock:
            if self._recorder is not None:
                recorder = self._recorder
                self._recorder = None
            else:
                recorder = None
        if recorder is not None:
            self._finish_recording(recorder)
            return
        if self._wait_for_frame() is None:
            self.get_logger().warn('尚无相机帧，未开始录像')
            return
        path = self.video_dir / ('record_' + time.strftime('%Y%m%d_%H%M%S') + '.avi')
        recorder = MjpegRecorder(path, self._on_record_error, self.request_fps)
        try:
            recorder.start()
        except Exception:
            recorder.stop()
            raise
        with self._state_lock:
            self._recorder = recorder
            self._record_path = path
            self._record_started = time.monotonic()
            self._record_error = None
        self.get_logger().info(f'开始 MJPEG 录像 {path}（按实际帧时间戳记录）')

    def _on_record_error(self, message):
        self._record_error = message
        self.get_logger().error(message)

    def _finish_recording(self, recorder):
        frames = recorder.stop()
        elapsed = time.monotonic() - self._record_started
        if self._record_error:
            self.get_logger().error(f'录像可能不完整：{self._record_path}')
        elif frames == 0:
            self._record_path.unlink(missing_ok=True)
            self.get_logger().warn('录像期间没有收到帧，未保留空 AVI')
        else:
            self.get_logger().info(
                f'已停止录像 {self._record_path}（{frames} 帧，实际时长 {elapsed:.1f}s）')

    def stdin_loop(self):
        try:
            for line in sys.stdin:
                if self._stopping.is_set():
                    break
                command = line.strip().lower()
                if command == '':
                    self.snapshot()
                elif command in ('r', 'rec'):
                    self.toggle_record()
                elif command in ('q', 'quit', 'exit'):
                    break
                else:
                    self.get_logger().info('未知命令：回车=截图  r=开始/停止录像  q=退出')
        except (EOFError, OSError):
            self.get_logger().info('标准输入不可用，使用 Ctrl+C 停止')

    def shutdown(self):
        self._stopping.set()
        with self._frame_cv:
            self._frame_cv.notify_all()
        with self._state_lock:
            recorder = self._recorder
            self._recorder = None
        if recorder is not None:
            self._finish_recording(recorder)
        if self._source is not None:
            if self._source.poll() is None:
                self._source.terminate()
                try:
                    self._source.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    self.get_logger().warn('SDK 拉流进程未退出，强制结束')
                    self._source.kill()
                    self._source.wait(timeout=3.0)
            self._source = None


def main(args=None):
    # --source is a local debugging override, not a ROS parameter.
    argv = sys.argv[1:] if args is None else args
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', default=default_frame_source())
    options, ros_args = parser.parse_known_args(argv)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = RecordNode(options.source)
        node.start()
        input_thread = threading.Thread(target=node.stdin_loop, daemon=True)
        input_thread.start()
        while rclpy.ok() and not node.stopping and not node.failed() and input_thread.is_alive():
            try:
                rclpy.spin_once(node, timeout_sec=0.2)
            except ExternalShutdownException:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
