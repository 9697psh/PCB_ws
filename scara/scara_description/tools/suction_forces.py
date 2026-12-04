"""보드 궤적 -> 그리퍼가 보드에 줘야 했던 힘 (numpy 만 필요. 실험·그래프 스크립트가 같이 쓴다).

흡착 관절의 내부 힘은 Surface Gripper 에서 직접 읽을 수 없어서, 보드의 운동에서 거꾸로 구한다:
  필요한 힘 F = m (a - g)  ->  수직(축방향) = m (a_z + 9.81),  수평(전단) = m |a_xy|
  필요한 토크 T_z = I_zz · α_z
(보드가 그리퍼에 붙어 있는 동안만 의미가 있다)
"""
import numpy as np

G = 9.81


def smooth(x, k=9):
    """이동 평균 (양 끝은 가장자리 값으로 채움). 240 Hz 위치를 두 번 미분할 때 잡음을 줄인다"""
    if len(x) < k:
        return x
    pad = k // 2
    xp = np.concatenate([np.repeat(x[:1], pad, 0), x, np.repeat(x[-1:], pad, 0)])
    ker = np.ones(k) / k
    if x.ndim == 1:
        return np.convolve(xp, ker, mode="valid")
    return np.stack([np.convolve(xp[:, i], ker, mode="valid") for i in range(x.shape[1])], 1)


def required_forces(t, pos, yaw, mass, izz):
    """t (N), pos (N,3) m, yaw (N) rad -> dict(수직 N, 수평 N, 토크 N·m) 각 (N,)"""
    if len(t) < 5:
        z = np.zeros(len(t))
        return dict(coax=z, shear=z, torque=z, fx=z, fy=z, yaw=np.asarray(yaw, float))
    p = smooth(np.asarray(pos, float))
    y = smooth(np.unwrap(np.asarray(yaw, float)))
    v = np.gradient(p, t, axis=0)
    a = smooth(np.gradient(v, t, axis=0), 5)
    w = np.gradient(y, t)
    al = smooth(np.gradient(w, t), 5)
    return dict(coax=mass * (a[:, 2] + G), shear=mass * np.hypot(a[:, 0], a[:, 1]), torque=izz * al,
                fx=mass * a[:, 0], fy=mass * a[:, 1], yaw=y)

