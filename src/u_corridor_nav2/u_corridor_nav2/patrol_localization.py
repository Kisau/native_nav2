"""Pure validation helpers for a stationary robot's cached AMCL pose."""

import math


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw(quaternion):
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2))


def quaternion_valid(quaternion):
    values = (quaternion.x, quaternion.y, quaternion.z, quaternion.w)
    if not all(math.isfinite(value) for value in values):
        return False
    length = sum(value * value for value in values)
    return 0.9 <= length <= 1.1


def transform_reason(transform, now, max_age=2.0):
    """A present transform must also be recent and numerically valid."""
    source = stamp_seconds(transform.header.stamp)
    if source <= 0 or not math.isfinite(source):
        return 'tf_invalid_stamp'
    age = now - source
    if age > max_age or age < -1.5:
        return 'tf_stale'
    t = transform.transform.translation
    if not all(math.isfinite(value) for value in (t.x, t.y, t.z)):
        return 'tf_invalid_position'
    if not quaternion_valid(transform.transform.rotation):
        return 'tf_invalid_rotation'
    return ''


def pose_reason(pose, transform, now, max_xy_variance=1.0,
                max_yaw_variance=1.0, max_position_difference=0.75,
                max_yaw_difference=0.75):
    """Validate cached AMCL evidence without treating reception as a new estimate.

    A historical AMCL stamp is allowed only while its pose remains consistent
    with a fresh map -> base_link transform and its covariance is usable.
    """
    if pose is None or pose.header.frame_id != 'map':
        return 'amcl_not_initialized'
    source = stamp_seconds(pose.header.stamp)
    if source <= 0 or not math.isfinite(source) or source - now > 1.5:
        return 'amcl_invalid_stamp'
    point = pose.pose.pose.position
    orientation = pose.pose.pose.orientation
    if not all(math.isfinite(value) for value in (point.x, point.y, point.z)) or not quaternion_valid(orientation):
        return 'amcl_invalid_pose'
    covariance = pose.pose.covariance
    if len(covariance) != 36:
        return 'amcl_invalid_covariance'
    for index, limit in ((0, max_xy_variance), (7, max_xy_variance),
                         (35, max_yaw_variance)):
        variance = covariance[index]
        if not math.isfinite(variance) or variance < 0 or variance > limit:
            return 'amcl_uncertain'
    tf_position = transform.transform.translation
    distance = math.hypot(point.x - tf_position.x, point.y - tf_position.y)
    heading_difference = math.atan2(math.sin(yaw(orientation) - yaw(transform.transform.rotation)),
                                    math.cos(yaw(orientation) - yaw(transform.transform.rotation)))
    if distance > max_position_difference or abs(heading_difference) > max_yaw_difference:
        return 'amcl_tf_mismatch'
    return ''
