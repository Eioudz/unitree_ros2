"""MJPEG recording through GStreamer's Python bindings (no encoder needed)."""

import threading
import time
from pathlib import Path

import gi

gi.require_version('Gst', '1.0')
gi.require_version('GstApp', '1.0')
from gi.repository import Gst, GstApp, GLib  # noqa: E402


class MjpegRecorder:
    """Write complete JPEG frames into AVI, finalizing its index on stop."""

    def __init__(self, path, on_error, fps):
        self.path = Path(path)
        self._on_error = on_error
        self._fps = fps
        self._lock = threading.Lock()
        self._accepting_frames = False
        self._frame_count = 0
        self._start_time = None
        self._last_pts = 0
        self._bus = None
        self._bus_thread = None
        self._bus_loop = None

        Gst.init(None)
        self.pipeline = Gst.Pipeline.new('go2_mjpeg_recorder')
        self.appsrc = Gst.ElementFactory.make('appsrc', 'jpeg_source')
        parser = Gst.ElementFactory.make('jpegparse', 'jpeg_parser')
        muxer = Gst.ElementFactory.make('avimux', 'avi_muxer')
        sink = Gst.ElementFactory.make('filesink', 'avi_sink')
        if not all((self.pipeline, self.appsrc, parser, muxer, sink)):
            raise RuntimeError('缺少 GStreamer 插件：需要 appsrc、jpegparse、avimux、filesink')

        self.appsrc.set_property('is-live', True)
        self.appsrc.set_property('format', Gst.Format.TIME)
        self.appsrc.set_property('block', False)
        self.appsrc.set_property('max-bytes', 64 * 1024 * 1024)
        self.appsrc.set_property('do-timestamp', False)
        sink.set_property('location', str(self.path))
        sink.set_property('sync', False)
        for element in (self.appsrc, parser, muxer, sink):
            self.pipeline.add(element)
        if not self.appsrc.link(parser) or not parser.link(muxer) or not muxer.link(sink):
            raise RuntimeError('无法连接 MJPEG GStreamer 管线')
        # AVI needs a nominal rate; explicit PTS preserve the real frame intervals.
        self.appsrc.set_caps(Gst.Caps.from_string(
            f'image/jpeg,framerate={int(self._fps)}/1'))

        self._bus = self.pipeline.get_bus()
        self._bus.add_signal_watch()
        self._bus.connect('message::eos', self._on_eos)
        self._bus.connect('message::error', self._on_bus_error)
        self._bus_thread = threading.Thread(target=self._run_bus, daemon=True)
        self._bus_thread.start()

    def _run_bus(self):
        self._bus_loop = GLib.MainLoop()
        self._bus_loop.run()

    def _on_eos(self, _bus, _message):
        if self._bus_loop is not None:
            self._bus_loop.quit()

    def _on_bus_error(self, _bus, message):
        error, debug = message.parse_error()
        if self._bus_loop is not None:
            self._bus_loop.quit()
        self._on_error(f'GStreamer 录像错误：{error.message}（{debug}）')

    def start(self):
        result = self.pipeline.set_state(Gst.State.PLAYING)
        if result == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError(f'无法启动录像：{self.path}')
        with self._lock:
            self._accepting_frames = True

    def push(self, jpeg):
        with self._lock:
            if not self._accepting_frames:
                return False
            buffer = Gst.Buffer.new_allocate(None, len(jpeg), None)
            buffer.fill(0, jpeg)
            now = time.monotonic_ns()
            if self._start_time is None:
                self._start_time = now
            pts = now - self._start_time
            if pts <= self._last_pts:
                pts = self._last_pts + 1
            buffer.pts = pts
            buffer.dts = Gst.CLOCK_TIME_NONE
            buffer.duration = round(Gst.SECOND / self._fps)
            self._last_pts = pts
            result = self.appsrc.emit('push-buffer', buffer)
            if result != Gst.FlowReturn.OK:
                self._accepting_frames = False
                self._on_error(f'GStreamer 拒绝视频帧：{result.value_nick}')
                return False
            self._frame_count += 1
            return True

    def stop(self, timeout=10.0):
        """Send EOS before shutting down; an unfinished AVI has no usable index."""
        with self._lock:
            if self.pipeline is None:
                return self._frame_count
            self._accepting_frames = False
            frame_count = self._frame_count
        self.appsrc.end_of_stream()
        self._bus_thread.join(timeout)
        if self._bus_thread.is_alive():
            self._on_error('GStreamer 未能及时写完 AVI 索引')
            if self._bus_loop is not None:
                self._bus_loop.quit()
            self._bus_thread.join(1.0)
        self.pipeline.set_state(Gst.State.NULL)
        self._bus.remove_signal_watch()
        with self._lock:
            self.pipeline = None
        return frame_count
