"""The body mount of a camera: from the pose of the camera to the pose of the person who wears it, and the check of
the camera tilt against the gravity that the board measured.

Python standard library only: the locate service runs it on the Halo, and the unit tests run it on the Mac.

A mount comes from station.toml ([camera.mount]) with each request to the locate service:
  yaw_deg     the direction of the camera, relative to the forward direction of the wearer. Counter-clockwise on
              the plan, like heading_deg: 0 = the camera looks forward, 90 = to the left of the wearer, 180 = back.
  forward_m   where the camera sits relative to the centre of the wearer: metres to the front,
  left_m      and metres to the left.
"""
import math


def wearer_pose(x: float, y: float, heading_deg: float, mount: dict) -> tuple[float, float, float]:
    """The position (plan metres) and the heading (degrees, -180 to 180) of the wearer of a camera at x, y that
    looks towards heading_deg."""
    heading = (heading_deg - mount.get("yaw_deg", 0.0) + 180.0) % 360.0 - 180.0
    h = math.radians(heading)
    forward, left = mount.get("forward_m", 0.0), mount.get("left_m", 0.0)
    # the forward direction of the wearer is (cos h, sin h) on the plan, the left direction is (-sin h, cos h)
    return (round(x - forward * math.cos(h) + left * math.sin(h), 3),
            round(y - forward * math.sin(h) - left * math.cos(h), 3),
            round(heading, 1))


def tilt_error_deg(measured: list[float], posed: list[float]) -> float:
    """The angle between the gravity that the board measured and the gravity that the pose gives, both in camera
    axes (x right, y down, z forward). A wrong pose from a false match tilts the camera away from the measurement."""
    dot = sum(a * b for a, b in zip(measured, posed))
    size = math.sqrt(sum(a * a for a in measured) * sum(b * b for b in posed))
    return math.degrees(math.acos(max(-1.0, min(1.0, dot / size))))
