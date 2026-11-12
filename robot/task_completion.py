"""Session-bound task completion tolerance; never changes live safety guards."""
import math
import os

VERSION = 1
DEFAULT_JOINT_DEGREES = .60
MIN_JOINT_DEGREES = .10
MAX_JOINT_DEGREES = 1.00

def validate_joint_degrees(value):
    if (type(value) not in (int,float) or not math.isfinite(value)
            or not MIN_JOINT_DEGREES <= value <= MAX_JOINT_DEGREES):
        raise ValueError('Task endpoint joint tolerance must be between 0.10 and 1.00 degrees')
    return float(value)

def parse_joint_degrees(value):
    try:
        return validate_joint_degrees(float(value))
    except (TypeError,ValueError,OverflowError):
        raise ValueError('Task endpoint joint tolerance must be between 0.10 and 1.00 degrees') from None

def configured_joint_degrees():
    return parse_joint_degrees(os.environ.get('AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES',str(DEFAULT_JOINT_DEGREES)))
