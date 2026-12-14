"""Per-connection FFmpeg settings for the experimental RTSP receiver."""

import time

import av


class LowDelayCapture:
    """Decode straight to RGB for the one-frame mailbox."""

    def __init__(self, config):
        options = {'rtsp_transport': config.transport, 'allowed_media_types': 'video',
                   'analyzeduration': '250000', 'probesize': '131072'}
        if config.transport == 'udp':
            options.update(max_delay='50000', reorder_queue_size='32')
        self.read_s = config.read_ms / 1000
        self.container = av.open(config.url, format='rtsp', container_options=options,
                                 timeout=(config.open_ms / 1000, self.read_s))
        try:
            if not self.container.streams.video:
                raise OSError('No video stream.')
            stream = self.container.streams.video[0]
            decoder = stream.codec_context
            self.codec = decoder.name
            # Avoid frame-thread lookahead while permitting parallel slice decoding.
            decoder.thread_type = 'SLICE'
            decoder.thread_count = 2
            decoder.flags |= av.codec.context.Flags.low_delay
            self.packets = self.container.demux(stream)
            self.frames = self._decode()
        except BaseException:
            self.container.close()
            raise

    def _decode(self):
        for packet in self.packets:
            if packet.is_corrupt:
                continue
            for frame in packet.decode():
                if not frame.is_corrupt:
                    yield frame
            if time.perf_counter() >= self.deadline:
                raise TimeoutError('No decodable video frame within the read interval.')

    def isOpened(self):
        return True

    def read(self):
        self.deadline = time.perf_counter() + self.read_s
        frame = next(self.frames, None)
        if frame is None:
            return False, None
        return True, frame.to_ndarray(format='rgb24')

    def release(self):
        self.frames.close()
        self.container.close()
