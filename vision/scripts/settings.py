"""Small validated configuration shared by the stand-alone commands."""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def read_config(path=None):
    path = Path(path or ROOT / 'config/detector.yaml').resolve()
    config = yaml.safe_load(path.read_text())
    for key, lower, upper in (
            ('confidence_threshold', 0, 1), ('nms_iou_threshold', 0, 1),
            ('inference_fps', .1, 60), ('max_frame_age_seconds', .05, 5),
            ('jpeg_quality', 10, 100), ('preview_width', 320, 1920),
            ('http_port', 1024, 65535), ('log_every_seconds', 1, 60),
            ('camera_open_timeout_ms', 500, 10000), ('camera_read_timeout_ms', 500, 5000),
            ('camera_reconnect_seconds', .1, 10), ('max_detections', 1, 300),
            ('warmup_iterations', 0, 100)):
        value = float(config[key])
        if not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError('Invalid configuration: ' + key)
    if config['classes'] != 'all' or config['input_size'] != 640:
        raise ValueError('This engine requires input_size=640 and classes=all')
    if not str(config['camera_url']).startswith('rtsp://'):
        raise ValueError('Expected the verified RTSP source; no automatic camera fallback')
    if config['http_host'] != '127.0.0.1':
        raise ValueError('Preview server must stay on loopback; access it through SSH')
    engine = Path(config['engine']).expanduser()
    config['engine'] = str(engine if engine.is_absolute() else path.parent.parent / engine)
    return config
