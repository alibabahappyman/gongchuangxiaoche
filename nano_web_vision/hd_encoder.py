"""Jetson preview only. Encode one current BGR frame per send opportunity."""
import cv2
import threading

slots = threading.BoundedSemaphore(6)


class Encoder:
    def __init__(self, image, max_width=1280):
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        Gst.init(None)
        self.gst = Gst
        h, w = image.shape[:2]
        width = min(w, max_width, 1280)
        self.size = (width, int(round(h * width / w / 2)) * 2)
        bitrate = {320:150000, 640:360000}.get(max_width, 950000)
        self.pipe = Gst.parse_launch(
            'appsrc name=input is-live=true format=time block=false '
            'caps=video/x-raw,format=I420,width={0},height={1},framerate=12/1 '
            '! nvvidconv ! video/x-raw(memory:NVMM),format=NV12 '
            '! nvv4l2h264enc bitrate={2} control-rate=1 profile=0 '
            'iframeinterval=12 idrinterval=12 insert-sps-pps=true insert-aud=true '
            '! video/x-h264,stream-format=byte-stream,alignment=au '
            '! appsink name=out sync=false async=false max-buffers=1 drop=true'.format(self.size[0], self.size[1], bitrate))
        self.src = self.pipe.get_by_name('input')
        self.sink = self.pipe.get_by_name('out')
        self.seq = 0
        if self.pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            self.close()
            raise RuntimeError('NVENC unavailable')

    def encode(self, image):
        gst = self.gst
        if image.shape[1::-1] != self.size:
            image = cv2.resize(image, self.size)
        raw = cv2.cvtColor(image, cv2.COLOR_BGR2YUV_I420).tobytes()
        buf = gst.Buffer.new_allocate(None, len(raw), None)
        buf.fill(0, raw)
        buf.pts = self.seq * gst.SECOND // 12
        buf.duration = gst.SECOND // 12
        self.seq += 1
        if self.src.emit('push-buffer', buf) != gst.FlowReturn.OK:
            raise RuntimeError('NVENC input failed')
        sample = self.sink.emit('try-pull-sample', 2 * gst.SECOND)
        if not sample:
            raise RuntimeError('NVENC timeout')
        out = sample.get_buffer()
        return out.extract_dup(0, out.get_size())

    def close(self):
        self.pipe.set_state(self.gst.State.NULL)
