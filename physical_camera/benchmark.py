"""Local aggregate metrics only. Times use the PC monotonic clock."""

import json

import av
import cv2
import numpy as np


def distribution(values):
    if not values:
        return None
    median, p95, maximum = np.percentile(values, [50, 95, 100])
    return dict(median=float(median), p95=float(p95), maximum=float(maximum))


class Benchmark:
    def __init__(self, path):
        self.path = path
        self.delivery = []
        self.render = []

    def save(self, config, status, start, end, first, image, reason, requested, headless):
        duration = end - start
        received = status['received']
        tail = status['age_s'] or 0.
        report = dict(
            mode=config.mode, transport=status['transport'], codec=status['codec'],
            opencv=cv2.__version__, pyav=av.__version__, preview=not headless,
            resolution=[image.shape[1], image.shape[0]] if image is not None else None,
            requested_s=requested, elapsed_s=duration, termination=reason, final_state=status['phase'],
            open_ms=config.open_ms, read_ms=config.read_ms, retry_s=config.retry_s,
            stale_s=config.stale_s, attempts=status['attempts'], reconnects=status['reconnects'],
            startup_ms=None if first is None else (first-start)*1000,
            received=received, consumed=len(self.delivery), skipped=received-len(self.delivery),
            received_fps=received/duration, consumed_fps=len(self.delivery)/duration,
            delivery_age_ms=distribution(self.delivery), preview_return_age_ms=distribution(self.render),
            stalls=status['stalls'] + int(tail > config.stale_s),
            longest_gap_ms=1000*max(status['max_gap_s'], tail) if received else None,
        )
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open('x', encoding='utf-8') as output:
            json.dump(report, output, indent=2, allow_nan=False)
        print(json.dumps(report, indent=2), flush=True)
        print(f'Benchmark: {self.path}', flush=True)
        return report
