"""Map/odometry/body transforms. All angles are radians."""
import math


def body_pose_in_map(transform, odometry):
    """Compose T_map_odom @ T_odom_body; never confuse frame origin with robot."""
    if not odometry or not odometry.get('fresh'):
        raise ValueError('里程计不新鲜，不能计算地图中的机器人位姿')
    if len(transform) != 4 or any(len(row) != 4 for row in transform):
        raise ValueError('定位变换必须为 4×4 矩阵')
    matrix = [[float(value) for value in row] for row in transform]
    if not all(math.isfinite(value) for row in matrix for value in row):
        raise ValueError('定位变换存在非有限值')
    roll, pitch, yaw = (float(odometry.get(key, 0.0)) for key in ('roll', 'pitch', 'yaw'))
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rotation = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                [-sp, cp*sr, cp*cr]]
    composed = [[sum(matrix[i][k]*rotation[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    position = [float(odometry[key]) for key in ('x', 'y', 'z')]
    xyz = [sum(matrix[i][k]*position[k] for k in range(3)) + matrix[i][3] for i in range(3)]
    result = dict(zip(('x', 'y', 'z'), xyz))
    result.update(roll=math.atan2(composed[2][1], composed[2][2]),
                  pitch=math.asin(max(-1.0, min(1.0, -composed[2][0]))),
                  yaw=math.atan2(composed[1][0], composed[0][0]))
    if not all(math.isfinite(value) for value in result.values()):
        raise ValueError('机器人位姿存在非有限值')
    return result
