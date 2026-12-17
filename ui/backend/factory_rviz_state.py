"""ROS-independent bounded display queues, map loading and connection guards."""

from array import array
from collections import OrderedDict, deque
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time


MAX_PAYLOAD = 32 * 1024 * 1024
MAX_QUEUE_BYTES = 64 * 1024 * 1024
MAX_EVENTS = 128


def atomic_json(path, value, durable=False):
    path = Path(path)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=str(path.parent),
                                         prefix=path.name + ".", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(value, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
            if durable:
                stream.flush()
                os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


@dataclass
class Packet:
    ident: int
    payload: bytes
    created: float
    max_age: float
    control: bool
    key: object
    token: object = None


class DisplayQueue:
    """Count queued AND in-flight bytes; never kill a link for a display drop.

    Control is FIFO and served first. Display/state records coalesce by key.
    A small reserved budget lets cancellation/acknowledgements bypass pressure.
    """
    def __init__(self, clock=time.monotonic, max_bytes=MAX_QUEUE_BYTES,
                 max_events=MAX_EVENTS, reserve=1024 * 1024, diagnostic=None):
        self.clock, self.max_bytes, self.max_events = clock, max_bytes, max_events
        self.reserve = min(reserve, max_bytes // 4)
        self.diagnostic = diagnostic or (lambda entry: None)
        self.condition = threading.Condition()
        self.controls, self.latest, self.inflight = deque(), OrderedDict(), {}
        self.bytes = self.peak_bytes = 0
        self.drops = {}

    @property
    def events(self):
        return len(self.controls) + sum(p.control for p in self.inflight.values())

    def note(self, reason, packet):
        self.drops[reason] = self.drops.get(reason, 0) + 1
        self.diagnostic({"reason": reason, "topic_id": packet.ident,
            "payload_bytes": len(packet.payload), "queue_bytes": self.bytes,
            "limit_bytes": self.max_bytes, "control_events": self.events,
            "event_limit": self.max_events, "age_seconds": round(self.clock() - packet.created, 3),
            "drop_count": self.drops[reason]})

    def put(self, ident, payload, control=False, max_age=1.0, key=None, token=None):
        packet = Packet(ident, payload, self.clock(), max_age, control,
                        ident if key is None else key, token)
        with self.condition:
            if len(payload) > MAX_PAYLOAD:
                self.note("oversize_control" if control else "oversize_display", packet)
                return False
            if control and self.events >= self.max_events:
                self.note("control_event_limit", packet)
                return False
            old = self.latest.pop(packet.key, None) if not control else None
            if old is not None:
                self.bytes -= len(old.payload)
                self.note("coalesced", old)
            limit = self.max_bytes if control else self.max_bytes - self.reserve
            while self.bytes + len(payload) > limit and self.latest:
                unused, discarded = self.latest.popitem(last=False)
                self.bytes -= len(discarded.payload)
                self.note("display_evicted", discarded)
            if self.bytes + len(payload) > limit:
                self.note("control_byte_limit" if control else "display_byte_limit", packet)
                return False
            if control:
                self.controls.append(packet)
            else:
                self.latest[packet.key] = packet
            self.bytes += len(payload)
            self.peak_bytes = max(self.peak_bytes, self.bytes)
            self.condition.notify()
            return True

    def take(self, timeout=.1):
        with self.condition:
            if not self.controls and not self.latest:
                self.condition.wait(timeout)
            while self.controls or self.latest:
                packet = self.controls.popleft() if self.controls else self.latest.popitem(last=False)[1]
                if packet.max_age is not None and self.clock() - packet.created > packet.max_age:
                    self.bytes -= len(packet.payload)
                    self.note("expired_control" if packet.control else "expired_display", packet)
                    continue
                self.inflight[id(packet)] = packet
                return packet
            return None

    def done(self, packet):
        with self.condition:
            if self.inflight.pop(id(packet), None) is not None:
                self.bytes -= len(packet.payload)

    def clear(self):
        with self.condition:
            self.controls.clear()
            self.latest.clear()
            # An active writer still owns its packet until it is closed/joined.
            self.bytes = sum(len(p.payload) for p in self.inflight.values())

    def contains_token(self, token):
        with self.condition:
            return any(p.token == token for p in list(self.controls) + list(self.inflight.values()))

    def snapshot(self):
        with self.condition:
            return {"bytes": self.bytes, "peak_bytes": self.peak_bytes,
                    "control_events": self.events, "display_slots": len(self.latest),
                    "inflight": len(self.inflight), "drops": dict(self.drops)}


def grid_descriptor(data, width, height, resolution, position, orientation, frame="map"):
    return {"width": width, "height": height, "resolution": float(resolution),
            "position": list(position), "orientation": list(orientation), "frame": frame,
            "occupancy_sha256": hashlib.sha256(memoryview(data).cast("B")).hexdigest()}


def same_grid(left, right):
    if not left or not right:
        return False
    if any(left.get(key) != right.get(key) for key in
           ("width", "height", "frame", "occupancy_sha256")):
        return False
    try:
        values = [(left["resolution"], right["resolution"])]
        values += list(zip(left["position"], right["position"]))
        values += list(zip(left["orientation"], right["orientation"]))
        return (len(left["position"]) == len(right["position"]) == 3
                and len(left["orientation"]) == len(right["orientation"]) == 4
                and all(math.isfinite(a) and math.isfinite(b)
                        and abs(a - b) <= 1e-6 for a, b in values))
    except (KeyError, TypeError, ValueError):
        return False


def companion(yaml_path):
    path = Path(yaml_path)
    candidates = [path.with_suffix('.pcd')]
    if path.parent.name == 'output':
        candidates.append(path.parent.parent/'input'/(path.stem+'.pcd'))
    return next((p for p in candidates if p.is_file()), None)


def load_local_map(yaml_path):
    """Nav2 trinary semantics, including strict thresholds and vertical flip."""
    import numpy as np
    from PIL import Image
    import yaml
    path = Path(yaml_path).resolve()
    meta = yaml.safe_load(path.read_text())
    if meta.get("mode", "trinary") != "trinary":
        raise ValueError("Only audited trinary maps are supported")
    resolution = float(meta["resolution"])
    origin = list(map(float, meta["origin"]))
    occupied, free = float(meta["occupied_thresh"]), float(meta["free_thresh"])
    if (not math.isfinite(resolution) or resolution <= 0 or len(origin) != 3
            or not all(map(math.isfinite, origin)) or not 0 <= free < occupied <= 1
            or meta.get("negate", 0) not in (0, 1)):
        raise ValueError("Invalid local map geometry/thresholds")
    image = Path(meta["image"])
    image = image if image.is_absolute() else path.parent / image
    with Image.open(image) as bitmap:
        if bitmap.format != "PPM" or bitmap.mode != "L":
            raise ValueError("Expected an 8-bit grayscale PGM")
        pixels = np.asarray(bitmap, dtype=np.uint8)
    if pixels.size > 16 * 1024 * 1024:
        raise ValueError("Local display map exceeds the bounded 16 Mi-cell limit")
    probability = pixels.astype(np.float64) / 255.0
    if not meta.get("negate", 0):
        probability = 1.0 - probability
    grid = np.full(pixels.shape, -1, dtype=np.int8)
    grid[probability > occupied] = 100
    grid[probability < free] = 0
    data = array("b", np.flipud(grid).tobytes())
    height, width = pixels.shape
    yaw = origin[2]
    descriptor = grid_descriptor(data, width, height, resolution,
                                 [origin[0], origin[1], 0.0],
                                 [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)])
    return {"yaml": str(path), "image": str(image.resolve()), "data": data,
            "descriptor": descriptor, "yaml_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "pgm_sha256": hashlib.sha256(image.read_bytes()).hexdigest()}


class GridCache:
    """Apply patches before coalescing complete display snapshots, never patches."""
    def __init__(self, max_cells=16 * 1024 * 1024):
        self.max_cells = max_cells
        self.data = None
        self.width = self.height = 0
        self.frame = None
        self.needs_base = True

    def full(self, width, height, data, frame):
        if width <= 0 or height <= 0 or width * height > self.max_cells or len(data) != width * height:
            self.invalidate()
            return False
        self.width, self.height, self.frame = width, height, frame
        self.data = array("b", data)
        self.needs_base = False
        return True

    def patch(self, x, y, width, height, data, frame):
        if (self.needs_base or frame != self.frame or x < 0 or y < 0
                or width <= 0 or height <= 0 or len(data) != width * height
                or x + width > self.width or y + height > self.height):
            self.invalidate()
            return False
        for row in range(height):
            start = (y + row) * self.width + x
            self.data[start:start + width] = array("b", data[row * width:(row + 1) * width])
        return True

    def invalidate(self):
        self.data = None
        self.needs_base = True


class LinkGuard:
    """A new epoch admits only new operator events after a matching handshake."""
    def __init__(self, expected_map=None, clock=time.monotonic, heartbeat_timeout=3.0):
        self.expected_map, self.clock, self.timeout = expected_map, clock, heartbeat_timeout
        self.epoch = 0
        self.connected = self.map_matches = False
        self.last_seen = None
        self.ready_wall_ns = 0
        self.reason = "offline"
        self.uncertain = False

    def handshake(self, descriptor, wall_ns):
        self.epoch += 1
        self.connected = True
        self.last_seen = self.clock()
        self.map_matches = same_grid(self.expected_map, descriptor)
        self.ready_wall_ns = wall_ns
        self.reason = "ready" if self.map_matches else "map_mismatch"

    def heartbeat(self):
        self.last_seen = self.clock()

    def disconnect(self, reason="disconnected"):
        self.epoch += 1
        self.connected = self.map_matches = False
        self.ready_wall_ns = 0
        self.reason = reason

    def live(self):
        if self.connected and self.last_seen is not None and self.clock() - self.last_seen > self.timeout:
            self.disconnect("heartbeat_timeout")
        return self.connected

    def allow(self, stamp_ns, epoch=None):
        return bool(self.live() and self.map_matches and not self.uncertain
                    and stamp_ns >= self.ready_wall_ns and stamp_ns > 0
                    and (epoch is None or epoch == self.epoch))

    def acknowledge(self):
        self.uncertain = False


class RetryPolicy:
    def __init__(self, clock=time.monotonic):
        self.clock, self.failures, self.due = clock, 0, 0

    def failed(self):
        delay = min(15, 2 ** min(self.failures + 1, 4))
        self.failures += 1
        self.due = self.clock() + delay
        return delay

    def ready(self):
        return self.clock() >= self.due
