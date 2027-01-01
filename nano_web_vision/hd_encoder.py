"""Jetson preview only. Encode one current BGR frame per send opportunity."""
import cv2
import threading

slots = threading.BoundedSemaphore(6)


class Encoder:
    def __init__(self, image, max_width=1280, reduced=False):
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        Gst.init(None)
        self.gst = Gst
        h, w = image.shape[:2]
        width = min(w, max_width, 1280)
        self.size = (width, int(round(h * width / w / 2)) * 2)
        bitrate = {320:150000, 640:360000}.get(max_width, 950000)
        self.max_width = max_width
        self.reduced = reduced
        self.since = None
        self.retry_after = 0
        if reduced:
            bitrate = int(bitrate*.70)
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

    def encode_relay(self, image, rtt, now):
        # This Jetson's NVENC bitrate is writable only in NULL/READY.
        # Switch at a GOP boundary after sustained pressure or recovery.
        change = rtt < .16 if self.reduced else rtt > .24
        if not change or now < self.retry_after:
            self.since = None
        elif self.since is None:
            self.since = now
        elif self.seq % 12 == 0 and now-self.since >= (5 if self.reduced else 2):
            self.retry_after = now+8
            self.since = None
            if slots.acquire(False):
                candidate = None
                try:
                    candidate = Encoder(image, self.max_width, not self.reduced)
                    data = candidate.encode(image)
                    if any(data[i+3] & 31 == 5 for i in range(len(data)-3)
                           if data[i:i+3] == b'\x00\x00\x01'):
                        self.pipe, candidate.pipe = candidate.pipe, self.pipe
                        self.src, self.sink = candidate.src, candidate.sink
                        self.seq, self.reduced = candidate.seq, candidate.reduced
                        return data
                except Exception as exc:
                    print('Preview bitrate switch skipped:', type(exc).__name__, flush=True)
                finally:
                    if candidate is not None:
                        candidate.close()
                    slots.release()
        return self.encode(image)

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
