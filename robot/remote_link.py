"""Shared session configuration for remote delivery; never changes local guards."""
import os

DEFAULT_TIMEOUT_MS=500
MIN_TIMEOUT_MS=100
MAX_TIMEOUT_MS=2000


def validate_timeout_ms(value):
    if type(value) is not int or not MIN_TIMEOUT_MS<=value<=MAX_TIMEOUT_MS:
        raise ValueError("Remote link timeout must be between 100 and 2,000 ms")
    return value


def parse_timeout_ms(value):
    if not isinstance(value,str) or not value.isascii() or not value.isdigit():
        raise ValueError("Remote link timeout must be a whole number of milliseconds")
    return validate_timeout_ms(int(value))


def configured_timeout_ms():
    return parse_timeout_ms(os.environ.get('AXOL_CONTROLLER_REMOTE_TIMEOUT_MS',str(DEFAULT_TIMEOUT_MS)))


def outstanding_capacity(timeout_ms):
    return max(32,(validate_timeout_ms(timeout_ms)+19)//20+7)
