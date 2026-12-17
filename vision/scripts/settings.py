"""Small validated configuration shared by the stand-alone commands."""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def read_config(path=None):
    path = Path(path or ROOT / 'config/detector.yaml').resolve()
    config = yaml.safe_load(path.read_text())
    config.setdefault('max_result_age_seconds',.3)
    if config['camera_backend']!='gstreamer_nvdec' or config['cuda_preprocess'] is not True:
        raise ValueError('Expected NVDEC and existing CUDA preprocessing')
    if config['relay_port']==config['http_port']:raise ValueError('Conflicting loopback ports')
    for key, lower, upper in (
            ('confidence_threshold', 0, 1), ('nms_iou_threshold', 0, 1),
            ('inference_fps', .1, 60), ('max_frame_age_seconds', .05, 5),
            ('max_result_age_seconds', .1, 1), ('relay_port',1024,65535),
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
        raise ValueError('Result server must stay on loopback; access it through SSH')
    engine = Path(config['engine']).expanduser()
    config['engine'] = str(engine if engine.is_absolute() else path.parent.parent / engine)
    return config
