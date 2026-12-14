"""Optional installed Jetson decoder. Created, read and released by capture thread only."""
import json
import time

import numpy as np


class NvdecCapture:
    def __init__(self, config):
        import gi
        gi.require_version('Gst', '1.0')
        gi.require_version('GstApp', '1.0')
        from gi.repository import Gst, GstApp
        Gst.init(None)
        self.Gst = Gst
        self.pipeline = None
        self.sink = None
        self.open_timeout = config['camera_open_timeout_ms'] / 1000
        self.read_timeout = config['camera_read_timeout_ms'] / 1000
        self.started = time.monotonic()
        self.last_frame = None
        self.source_pts_ms = None
        self.fps = None
        # Same RTSP service and original resolution. Explicit byte-stream/au is
        # required by the installed nvv4l2decoder; otherwise it emits no frames.
        description = (
            'rtspsrc location=' + json.dumps(config['camera_url']) +
            ' protocols=tcp latency=50 drop-on-latency=true tcp-timeout=5000000 '
            '! application/x-rtp,media=video,encoding-name=H264 '
            '! rtph264depay ! h264parse config-interval=-1 disable-passthrough=true '
            '! video/x-h264,stream-format=byte-stream,alignment=au ! nvv4l2decoder '
            '! nvvidconv ! video/x-raw,format=BGRx ! videoconvert '
            '! video/x-raw,format=BGR '
            '! appsink name=frames max-buffers=1 drop=true sync=false')
        try:
            self.pipeline = Gst.parse_launch(description)
            self.sink = self.pipeline.get_by_name('frames')
            self.bus = self.pipeline.get_bus()
            if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError('NVDEC pipeline failed to start')
        except BaseException:
            self.release()
            raise

    def read(self):
        sample = self.sink.emit('try-pull-sample', self.Gst.SECOND // 10)
        if sample is None:
            message = self.bus.pop_filtered(self.Gst.MessageType.ERROR | self.Gst.MessageType.EOS)
            if message is not None:
                if message.type == self.Gst.MessageType.EOS:
                    raise RuntimeError('Wide RTSP ended')
                error, _debug = message.parse_error()
                raise RuntimeError('NVDEC stream error: ' + str(error))
            base = self.started if self.last_frame is None else self.last_frame
            timeout = self.open_timeout if self.last_frame is None else self.read_timeout
            if time.monotonic() - base > timeout:
                raise RuntimeError('NVDEC wide RTSP receive timeout')
            return None
        caps = sample.get_caps().get_structure(0)
        width, height = caps.get_value('width'), caps.get_value('height')
        if not 0 < width <= 4096 or not 0 < height <= 2160:
            raise ValueError('Invalid decoded dimensions')
        rate = caps.get_value('framerate')
        if rate is not None and rate.denom and rate.num:
            self.fps = float(rate.num) / rate.denom
        buffer = sample.get_buffer()
        data = buffer.extract_dup(0, buffer.get_size())
        # GStreamer pads rows to four-byte boundaries. Only the final frame is
        # retained; its immutable bytes own the BGR view until inference ends.
        stride = ((width * 3 + 3) // 4) * 4
        if len(data) != stride * height:
            raise ValueError('Unexpected decoded BGR row stride')
        image = np.frombuffer(data, np.uint8).reshape(height, stride)[:, :width * 3].reshape(height, width, 3)
        self.source_pts_ms = None if buffer.pts == self.Gst.CLOCK_TIME_NONE else int(buffer.pts) / 1e6
        self.last_frame = time.monotonic()
        return image

    def release(self):
        if self.pipeline is not None:
            self.pipeline.set_state(self.Gst.State.NULL)
            self.pipeline.get_state(self.Gst.SECOND * 2)
            self.pipeline = self.sink = None
