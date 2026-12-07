"""Rigid pose composition; mounting geometry is obtained from TF, not constants."""
import numpy as np
from tf.transformations import quaternion_matrix, quaternion_from_matrix


def pose_matrix(position, orientation):
    q = np.array([orientation.x, orientation.y, orientation.z, orientation.w], dtype=float)
    t = np.array([position.x, position.y, position.z], dtype=float)
    norm = np.linalg.norm(q)
    if (not np.all(np.isfinite(q)) or not np.all(np.isfinite(t))
            or not np.isfinite(norm) or norm < 1e-12):
        raise ValueError("Invalid pose or transform")
    result = quaternion_matrix(q / norm)
    result[:3, 3] = t
    return result


def inverse_rigid(matrix):
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -result[:3, :3].dot(matrix[:3, 3])
    return result


def front_pose(world_from_rear, base_from_rear):
    return world_from_rear.dot(inverse_rigid(base_from_rear))


def fill_pose(pose, matrix):
    pose.position.x, pose.position.y, pose.position.z = matrix[:3, 3]
    q = quaternion_from_matrix(matrix)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q


def offset_covariance(covariance, world_offset):
    """Propagate fixed-axis pose uncertainty through a change of reference point.

    Does not include articulation-angle calibration or measurement uncertainty.
    """
    x, y, z = world_offset
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    jacobian = np.eye(6)
    jacobian[:3, 3:] = -skew
    source = np.array(covariance, dtype=float).reshape(6, 6)
    return (jacobian.dot(source).dot(jacobian.T)).reshape(36).tolist()
