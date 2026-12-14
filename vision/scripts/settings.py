"""Small validated configuration shared by the stand-alone commands."""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def read_config(path=None):
    path = Path(path or ROOT / 'config/detector.yaml').resolve()
    config = yaml.safe_load(path.read_text())
    config.setdefault('max_result_age_seconds',.3)
    config.setdefault('decoder_threads',6)
    config.setdefault('encode_raw_preview',False)
    config.setdefault('camera_backend','ffmpeg')
    config.setdefault('cuda_preprocess',False)
    if not isinstance(config['cuda_preprocess'],bool):raise ValueError('cuda_preprocess must be boolean')
    if config['camera_backend'] not in ('ffmpeg','gstreamer_nvdec'):
        raise ValueError('Invalid camera_backend')
    for key, lower, upper in (
            ('confidence_threshold', 0, 1), ('nms_iou_threshold', 0, 1),
            ('inference_fps', .1, 60), ('max_frame_age_seconds', .05, 5),
            ('max_result_age_seconds', .1, 1), ('decoder_threads', 1, 16),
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
    if not isinstance(config['encode_raw_preview'],bool):raise ValueError('encode_raw_preview must be boolean')
    engine = Path(config['engine']).expanduser()
    config['engine'] = str(engine if engine.is_absolute() else path.parent.parent / engine)
    return config
