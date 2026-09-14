"""Bounded contract validator for a D435 grid-evidence bundle: shape and
internal consistency only.  Provenance hashes are shape-checked, never
recomputed, so this does not authenticate a device or its artifacts.
"""

import math

_PIX_TOL, _MAT_TOL, _ZERO_TOL = 1e-6, 1e-9, 1e-12
_HEX = frozenset("0123456789abcdefABCDEF")
_FRAME_ID = "camera_depth_optical_frame"
_SDK_MODEL, _ROS_MODEL = "Brown Conrady", "plumb_bob"
_I3 = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
_Z3, _Z5 = [0.0, 0.0, 0.0], [0.0] * 5


def _get(obj, key):
    return obj.get(key) if isinstance(obj, dict) else None


def _mapping(bag, value, where):
    if isinstance(value, dict):
        return value
    bag.append("%s: missing or not an object" % where)
    return None
def _expected(bag, value, where, expected):
    if value != expected:
        bag.append("%s: expected %r, got %r" % (where, expected, value))
def _seq(bag, value, where, count):
    try:
        ok = (isinstance(value, (list, tuple)) and len(value) == count
              and all(type(v) in (int, float) and math.isfinite(v) for v in value))
    except (OverflowError, ValueError):
        ok = False
    if not ok:
        bag.append("%s: expected %d finite numbers" % (where, count))
        return None
    return [float(v) for v in value]
def _exact(bag, value, where, expected, tol):
    got = _seq(bag, value, where, len(expected))
    if got is not None and any(abs(a - b) > tol for a, b in zip(got, expected)):
        bag.append("%s: values differ from %r beyond %g" % (where, expected, tol))
def _positive_int(bag, value, where):
    if type(value) is int and value > 0:
        return value
    bag.append("%s: expected a positive integer" % where)
    return None
def _dimensions(bag, obj, where):
    width = _positive_int(bag, _get(obj, "width"), where + ".width")
    height = _positive_int(bag, _get(obj, "height"), where + ".height")
    return None if width is None or height is None else (width, height)
def _intrinsics(bag, value, where):
    k = _seq(bag, value, where, 4)
    if k is not None and (k[0] <= 0.0 or k[1] <= 0.0):
        bag.append("%s: focal lengths must be positive" % where)
        return None
    return k


def _node(bag, parent, prefix, name, fmt, fps=False):
    where = prefix + name
    node = _mapping(bag, _get(parent, name), where)
    _expected(bag, _get(node, "format"), where + ".format", fmt)
    if fps:
        return _dimensions(bag, node, where), _positive_int(bag, _get(node, "fps"), where + ".fps")
    _expected(bag, _get(node, "distortion_model"), where + ".distortion_model", _SDK_MODEL)
    _exact(bag, _get(node, "coeffs"), where + ".coeffs", _Z5, _ZERO_TOL)
    return _dimensions(bag, node, where), _intrinsics(bag, _get(node, "intrinsics"),
                                                      where + ".intrinsics")


def _sha256(bag, value, where):
    if (not isinstance(value, str) or len(value) != 64
            or any(char not in _HEX for char in value)):
        bag.append("%s: expected 64 hex digits" % where)


def validate_grid_evidence(evidence):
    """Validate one bundle; return {"valid": bool, "reasons": [str]}."""
    reasons = []
    root = _mapping(reasons, evidence, "evidence")
    current = _mapping(reasons, _get(root, "current"), "current")
    recorded = _mapping(reasons, _get(root, "recorded"), "recorded")
    provenance = _mapping(reasons, _get(root, "provenance"), "provenance")

    serial, rec_serial = _get(current, "serial"), _get(recorded, "serial")
    for value, where in ((serial, "current.serial"), (rec_serial, "recorded.serial")):
        if not isinstance(value, str) or not value.strip():
            reasons.append("%s: expected a non-empty serial" % where)
    if (isinstance(serial, str) and isinstance(rec_serial, str) and serial.strip()
            and rec_serial.strip() and serial != rec_serial):
        reasons.append("serial: current %r != recorded %r" % (serial, rec_serial))

    sdk = [_node(reasons, current, "current.", name, fmt)
           for name, fmt in (("depth", "Z16"), ("ir1", "Y8"))]
    rec = [_node(reasons, recorded, "recorded.", name, fmt, fps=True)
           for name, fmt in (("depth_profile", "Z16"), ("ir1_profile", "Y8"))]
    if None not in (rec[0][1], rec[1][1]) and rec[0][1] != rec[1][1]:
        reasons.append("recorded fps: %r != %r" % (rec[0][1], rec[1][1]))

    where = "recorded.depth_camera_info"
    info = _mapping(reasons, _get(recorded, "depth_camera_info"), where)
    _expected(reasons, _get(info, "frame_id"), where + ".frame_id", _FRAME_ID)
    _expected(reasons, _get(info, "distortion_model"), where + ".distortion_model", _ROS_MODEL)
    _exact(reasons, _get(info, "coeffs"), where + ".coeffs", _Z5, _ZERO_TOL)
    _exact(reasons, _get(info, "rectification"), where + ".rectification", _I3, _MAT_TOL)
    info_k = _intrinsics(reasons, _get(info, "intrinsics"), where + ".intrinsics")

    if info_k is not None:
        fx,fy,cx,cy = info_k
        _exact(reasons, _get(info, "projection"), where + ".projection",
               [fx,0.,cx,0.,0.,fy,cy,0.,0.,0.,1.,0.], _PIX_TOL)
    dims = [sdk[0][0], sdk[1][0], rec[0][0], rec[1][0], _dimensions(reasons, info, where)]
    if all(dim is not None for dim in dims) and len(set(dims)) != 1:
        reasons.append("image dimensions differ: %r" % (dims,))

    for left, right, label in ((sdk[0][1], sdk[1][1], "depth/ir1"),
                               (sdk[0][1], info_k, "depth/recorded camera_info")):
        if left is not None and right is not None and any(
                abs(a - b) > _PIX_TOL for a, b in zip(left, right)):
            reasons.append("intrinsics mismatch (%s) beyond %g px" % (label, _PIX_TOL))

    where = "current.depth_to_ir1"
    ext = _mapping(reasons, _get(current, "depth_to_ir1"), where)
    _exact(reasons, _get(ext, "rotation"), where + ".rotation", _I3, _MAT_TOL)
    _exact(reasons, _get(ext, "translation"), where + ".translation", _Z3, _MAT_TOL)

    for key in ("current_sdk_sha256", "recorded_rosout_sha256", "recorded_camera_info_sha256"):
        _sha256(reasons, _get(provenance, key), "provenance." + key)

    return {"valid": not reasons, "reasons": reasons}
