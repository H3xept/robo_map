"""When a pose with few inliers still is a fix: it agrees with the last strong fix of the camera.

Python standard library only: the locate service runs it on the Halo, and the unit tests run it on the Mac.

A strong fix is a pose with at least `min_inliers` inliers. A camera with a weak view (far walls, people in front)
gets such a pose from one picture and only 6 to 11 inliers from the next, so its fix comes and goes. A pose from
false matches lies anywhere, also kilometres from the venue. A pose with few inliers that lies at the last strong fix
and looks the same way is therefore a pose from true matches, and the service keeps the fix.

Measured with the locate service on 24 pictures of a camera that stood still at a weak view (2026-12-05), with
`min_inliers` = 12: 5 strong fixes. 8 poses with 6 to 11 inliers lay within 1.1 m and 3° of the strong fix before
them, and are kept fixes. One pose from false matches had 7 inliers, lay 10.8 m away and looked 77° to the side.
"""
import math

KEEP_MIN_MATCHES = 6    # after a strong fix, the service solves a pose from this many 2D-3D matches
KEEP_MIN_INLIERS = 6    # fewest inliers of a kept fix: the 3 points of the pose and 3 more that agree with it
KEEP_M = 1.5            # a kept fix lies at most this far from the last strong fix, in plan metres
KEEP_DEG = 15.0         # and its heading differs at most this much


def keeps_fix(strong: tuple[float, float, float] | None, x: float, y: float, heading_deg: float, inliers: int) -> bool:
    """True when a pose at x, y (plan metres) that looks towards heading_deg agrees with `strong`: the x, y and
    heading_deg of the last strong fix of the same camera, None before the first."""
    if strong is None or inliers < KEEP_MIN_INLIERS:
        return False
    turn = abs((heading_deg - strong[2] + 180.0) % 360.0 - 180.0)
    return math.hypot(x - strong[0], y - strong[1]) <= KEEP_M and turn <= KEEP_DEG
