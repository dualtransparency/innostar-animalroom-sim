"""Latest-only file telemetry reader for the GUI. No device/control interfaces.

JPEG slots can be overwritten in ~130 ms. Read their metadata and decode bytes
on one persistent worker, independently of rendering. The mailbox holds one
complete immutable result; a busy GUI skips obsolete frames instead of queuing
them. Source timestamps and validity are never renewed by the display worker.
"""
import threading
import time

from PySide6.QtGui import QImage

from twin_image_presentation import rotate_image


def read_measurements(snapshot_reader, image_reader, telemetry_dir,
                      previous_images=None, previous_versions=None, *, images_enabled=True):
    started = time.perf_counter()
    cached = dict(previous_images or {})
    hashes = dict(previous_versions or {})
    snapshot, decoded, versions = {}, {}, {}
    try:
        # One immediate retry reads metadata again, not the overwritten path
        # against an obsolete hash. Each returned frame belongs to this snapshot.
        for attempt in range(2):
            snapshot = snapshot_reader()
            decoded, versions, failed = {}, {}, False
            if not images_enabled:
                break  # Keep telemetry fresh without loading any bitmap files.
            refs = snapshot.get('image_refs', {})
            for key in ('left', 'depth_left', 'depth', 'thermal'):
                info = refs.get(key, {})
                if info.get('valid') is not True or image_reader is None:
                    continue
                digest = info.get('sha256')
                try:
                    if digest and digest == hashes.get(key) and key in cached:
                        image = cached[key]
                    else:
                        image = QImage.fromData(image_reader(info, telemetry_dir))
                        if image.isNull():
                            raise ValueError('Invalid image data')
                        image = rotate_image(key, image)
                    decoded[key], versions[key] = image, digest
                except (OSError, ValueError, TypeError):
                    failed = True
            if not failed or attempt == 1:
                break
            cached.update(decoded)
            hashes.update(versions)
        # The rectified RGB/depth pair must come from the same metadata read.
        if not all(key in decoded for key in ('depth', 'depth_left')):
            for key in ('depth', 'depth_left'):
                decoded.pop(key, None)
                versions.pop(key, None)
        return snapshot, decoded, versions, time.perf_counter()-started
    except (OSError, ValueError, TypeError, KeyError) as exc:
        return {'error': str(exc)}, {}, {}, time.perf_counter()-started


class LatestMeasurements:
    """One read-only worker and a bounded mailbox, with no queued Qt signals.

    Consumers must treat returned snapshots and QImages as immutable and still
    check their original timestamps when displaying or using measurements.
    """
    def __init__(self, snapshot_reader, image_reader, telemetry_dir, hz=20):
        self.snapshot_reader = snapshot_reader
        self.image_reader = image_reader
        self.telemetry_dir = telemetry_dir
        self.period = 1. / max(1., min(30., float(hz)))
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._sequence = 0
        self._result = None
        self._started_at = None
        self._image_counts = {}
        self._errors = 0
        self._max_read_s = 0.
        self._completed_at = None
        self._images_enabled = True
        self._image_generation = 0

    def set_images_enabled(self, enabled):
        """GUI preview policy only; never touches shared camera acquisition."""
        enabled = bool(enabled)
        with self._lock:
            if enabled == self._images_enabled:
                return
            self._images_enabled = enabled
            self._image_generation += 1
            # Discard cached previews immediately. An in-flight read from the
            # previous generation is also discarded before publication below.
            if self._result is not None:
                self._result = (self._result[0], {}, {}, self._result[3])
                self._sequence += 1

    def start(self):
        if self._thread is None and self.snapshot_reader is not None:
            self._started_at = time.monotonic()
            self._thread = threading.Thread(target=self._run,
                                            name='dengo-measured-images', daemon=True)
            self._thread.start()

    def _run(self):
        images, versions = {}, {}
        while not self._stop.is_set():
            started = time.monotonic()
            with self._lock:
                enabled, generation = self._images_enabled, self._image_generation
            try:
                result = read_measurements(self.snapshot_reader, self.image_reader,
                                           self.telemetry_dir, images, versions, images_enabled=enabled)
            except Exception as exc:
                # Surface unexpected reader failures, never leave a frozen
                # apparently healthy latest result in the mailbox.
                result = ({'error': str(exc)}, {}, {}, time.monotonic()-started)
            with self._lock:
                if generation != self._image_generation or not self._images_enabled:
                    result = (result[0], {}, {}, result[3])
                for key, digest in result[2].items():
                    if digest != versions.get(key):
                        self._image_counts[key] = self._image_counts.get(key, 0)+1
                self._errors += bool(result[0].get('error'))
                self._max_read_s = max(self._max_read_s, result[3])
                self._result = result
                self._sequence += 1
                self._completed_at = time.monotonic()
            images, versions = result[1:3]
            self._stop.wait(max(0., self.period-(time.monotonic()-started)))

    def latest(self):
        with self._lock:
            if self._completed_at is not None and time.monotonic()-self._completed_at > .25:
                # A stalled worker must not keep an old snapshot marked valid.
                # A distinct token lets the GUI invalidate its cache once; a
                # recovering worker produces a normal positive token again.
                return -self._sequence, ({'error': 'measurement_worker_stalled'}, {}, {}, 0.)
            return self._sequence, self._result

    def report(self):
        with self._lock:
            return dict(samples=self._sequence, errors=self._errors,
                        new_images=dict(self._image_counts), max_read_ms=self._max_read_s*1000,
                        elapsed_s=time.monotonic()-self._started_at if self._started_at else 0.,
                        poll_hz=1./self.period, mailbox_capacity=1,
                        images_enabled=self._images_enabled)

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.)
