"""Lite3 RTK Stage-1: georeferencing and RTK auto-initialization (outdoor mapping only)."""
__version__ = '1.0.0'
DATA_SOURCE_DIAGNOSTIC = 'REAL_GNSS_DIAGNOSTIC_ONLY'
DATA_SOURCE_SIMULATION = 'SIMULATION_ONLY'
DATA_SOURCE_MAPPING = 'REAL_MAPPING_SESSION'
OUTDOOR_ONLY_RULE = ('RTK mapping is supported for outdoor use only; indoor and other '
                     'environments are not supported.')
