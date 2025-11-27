import numpy as np

from scipy.interpolate import CubicSpline
from klampt.math import so3
from utility.transform import distance_quaternion, distance_R, distance_Euclidean, R_to_quaternion, quaternion_to_rotvec, euler_to_R, SO3_log, so3_exp
# from vis import plot_3D_curve


def se3_interplation(T_01, T_02):
    pass

def SO3_interplation(Rs, num):
    """ interplating angle of rotation vector """
    assert len(Rs.shape) == 3 and Rs.shape[0]>=2 and Rs.shape[1] == 3 and Rs.shape[2] == 3
    rotvec_list = [SO3_log(np.dot(Rs[i].T, Rs[i+1])) for i in range(len(Rs)-1)]
    angle_list = np.array([np.linalg.norm(v) for v in rotvec_list])
    axis_list = [rotvec_list[i] / angle_list[i] for i in range(len(angle_list))]
    if angle_list.sum() == 0:
        return [Rs[0]]
    weight_list = np.int32(np.floor(angle_list / angle_list.sum() * num))
    weight_list[-1] += num - weight_list.sum()
    res = []
    for i in range(len(Rs)-1):
        weight = weight_list[i]
        angle = angle_list[i]
        axis = axis_list[i]

        if angle != 0:
            
            for t in np.linspace(0, angle, weight):
                rv_interp = t * axis
                res.append(np.dot(Rs[i], so3_exp(rv_interp)))
    return res
    


def _slerp(qs, num):
    """ SLERP """
    assert len(qs.shape) == 2 and qs.shape[0]>=2 and qs.shape[1] == 4
    theta_list = np.array([distance_quaternion(qs[i], qs[i+1]) for i in range(len(qs)-1)])
    if theta_list.sum() == 0:
        return [qs[0]]
    weight_list = np.int32(np.floor(theta_list / theta_list.sum() * num))
    weight_list[-1] += num - weight_list.sum()
    res = []
    for i in range(len(qs)-1):
        theta = theta_list[i]
        weight = weight_list[i]

        if theta != 0:
            q1 = qs[i]
            q2 = qs[i+1]
            for t in np.linspace(0, 1, weight):
                q_interp = (np.sin((1 - t) * theta) * q1 + np.sin(t * theta) * q2) / np.sin(theta)
                res.append(q_interp)
    return res


def _lerp(points, num):
    """ LERP """
    assert len(points.shape) == 2 and points.shape[0]>=2
    d_list = np.array([distance_Euclidean(points[i], points[i+1]) for i in range(len(points)-1)])
    if d_list.sum() == 0:
        return [points[0]]
    weight_list = np.int32(np.floor(d_list / d_list.sum() * num))
    weight_list[-1] += num - weight_list.sum()
    res = []
    for i in range(len(points)-1):
        d = d_list[i]
        weight = weight_list[i]

        if d != 0:
            p1 = points[i]
            p2 = points[i+1]
            for t in np.linspace(0, 1, weight):
                p_interp = (1-t) * p1 + t * p2
                res.append(p_interp)
    return res


def lerp(p1, p2, delta_meter=0.01):
    """ LERP """
    N = np.max(np.ceil(np.abs(p2-p1) / delta_meter))
    p_waypoints = np.linspace(p1, p2, N).tolist()

    return p_waypoints



def slerp(q1, q2, delta_degree=10.):
    """ SLERP """
    pass

    
def cubicspline(points, num):
    """ Cubic Spline """
    assert len(points.shape) == 2 and points.shape[0]>=2
    d_list = np.array([distance_Euclidean(points[i], points[i+1]) for i in range(len(points)-1)])
    d_list = d_list / d_list.sum()
    t = np.concatenate([[0], np.cumsum(d_list)])
    func = CubicSpline(t, points, axis=0)
    res = func(np.linspace(0, 1, num))

    return res


if __name__ == "__main__":
    num = 100

    # 示例使用
    t1 = np.array([0, 0, 0])
    R1 = np.eye(3)

    t2 = np.array([0.5, 0.7, 0.3])
    R2 = euler_to_R([np.pi/3, np.pi/6, 0], order="XYZ")

    t3 = np.array([1, 1, 1])
    R3 = euler_to_R([np.pi/2, np.pi/2, 0], order="XYZ")
    
    points = np.concatenate([[t1], [t2], [t3]], axis=0)

    qs = np.concatenate([[R_to_quaternion(R1)], [R_to_quaternion(R2)], [R_to_quaternion(R3)]], axis=0)
    Rs = np.concatenate([[R1], [R2], [R3]], axis=0)
    
    translation_res1 = cubicspline(points, num)
    translation_res2 = lerp(points, num)
    orientation_res1 = slerp(qs, num)
    orientation_res2 = SO3_interplation(Rs, num)

    rotvec_res1 = np.concatenate([[quaternion_to_rotvec(q)] for q in orientation_res1], axis=0)
    rotvec_res2 = np.concatenate([[SO3_log(R)] for R in orientation_res2], axis=0)
    key_rotvec = np.concatenate([[SO3_log(Rs[i])] for i in range(len(Rs))], axis=0)
    
    # plot_3D_curve(data=[translation_res1, translation_res2], label=["cubic", "lerp"], keypoints=points)

    # plot_3D_curve(data=[rotvec_res1, rotvec_res2], label=["slerp", "SO3"], keypoints=key_rotvec)
    