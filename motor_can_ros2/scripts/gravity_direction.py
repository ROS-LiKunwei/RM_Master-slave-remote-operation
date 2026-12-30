"""固定基座、小倾角辨识。重力矩对基座重力向量线性，幅值固定以消除尺度歧义。"""
import numpy as np
import pinocchio as pin

G = 9.80665


def basis(model, q, cfg):
    direction = np.array(cfg['gravity_model_joint_directions'])
    angles = q * direction + cfg['gravity_model_joint_offsets_rad']
    data = model.createData()
    saved = model.gravity.linear.copy()
    matrix = np.empty((len(q), 6, 3))
    try:
        for j, unit in enumerate(np.eye(3)):
            model.gravity.linear = unit
            for k, pose in enumerate(angles):
                matrix[k, :, j] = direction * pin.computeGeneralizedGravity(model, data, pose)
    finally:
        model.gravity.linear = saved
    return matrix


def solve(B, y, initial, fixed=False):
    # 每轮先消去各轴比例与常值偏差，再用剩余的姿态变化求两个倾角自由度。
    g = G * initial / np.linalg.norm(initial)
    weights = np.ones_like(y)
    # 实测静摩擦残差会使稳健权重收敛较慢，留一法也需要足够的迭代次数。
    for _ in range(100):
        x = B @ g
        jac, errors, slopes = [], [], []
        tangent = np.vstack((np.eye(2), -g[:2] / g[2]))
        for j in range(y.shape[1]):
            w = weights[:, j]
            A = np.column_stack((x[:, j], np.ones(len(x)))) * w[:, None]
            inv = np.linalg.pinv(A)
            b = y[:, j] * w
            coeff = inv @ b
            slopes.append(coeff[0])
            r = y[:, j] - x[:, j]*coeff[0] - coeff[1]
            J = (B[:, j] @ tangent) * coeff[0] * w[:, None]
            jac.append(J - A @ (inv @ J))
            errors.append(w*r)
            weights[:, j] = np.sqrt(np.minimum(1., .08/np.maximum(np.abs(r), 1e-10)))
        if fixed:
            continue
        J = np.vstack(jac)
        delta, _, rank, s = np.linalg.lstsq(J, np.concatenate(errors), rcond=None)
        if rank < 2 or s[-1] < .05 or s[0]/s[-1] > 30:
            raise ValueError('direction_unobservable')
        if np.linalg.norm(delta) < 1e-7:
            break
        g += tangent @ delta
        g *= G / np.linalg.norm(g)
        if g[2] > -G*np.cos(np.deg2rad(10)):
            raise ValueError('outside_small_tilt_model')
    else:
        if not fixed:
            raise ValueError('not_converged')
    if not np.all((np.array(slopes) > 0) & (np.array(slopes) <= 1.2)):
        raise ValueError('implausible_reference_scales')
    return g, np.array(slopes)


def estimate(model, cfg, train, test):
    initial = np.asarray(cfg['gravity_in_base_m_s2'], dtype=float)
    info = dict(status='insufficient_poses', current_m_s2=initial.tolist())
    if len(train) < 12 or len(test) < 4:
        return info
    if initial[2] > -.98*G or np.ptp(train[:, 0]) < 1.0 or np.ptp(test[:, 0]) < .5:
        return dict(info, status='check_mount_and_J1_span')
    B = basis(model, train[:, :6], cfg)
    V = basis(model, test[:, :6], cfg)
    # J2、J3 的力臂较大，用于辨识方向，避免低信噪比的腕部和 J1 支配结果。
    ref, y = B[:, 1:3], train[:, 13:15]
    if np.min(np.std(ref @ initial, axis=0)) < .2:
        return dict(info, status='weak_reference_axes')
    try:
        g, k = solve(ref, y, initial)
        old, k0 = solve(ref, y, initial, fixed=True)
        loo = [solve(np.delete(ref, n, 0), np.delete(y, n, 0), initial)[0]
               for n in range(len(train))]
    except ValueError as exc:
        return dict(info, status=str(exc))
    shift = np.rad2deg(np.arccos(np.clip(np.array(loo) @ g/G**2, -1, 1))).max()
    # 验证集不参与拟合，比较两种方向各自拟合比例后的实际前馈，均不注入偏置。
    def rms(vector, scales):
        return np.sqrt(np.mean(((V[:, 1:3] @ vector)*scales-test[:, 13:15])**2))
    before, after = rms(old, k0), rms(g, k)
    info.update(fitted_m_s2=g.tolist(), tilt_deg=float(np.rad2deg(np.arccos(np.clip(-g[2]/G,-1,1)))),
                loo_max_deg=float(shift), baseline_rmse_Nm=float(before), fitted_rmse_Nm=float(after))
    if shift > .75 or after > .25 or before-after < max(.01, .05*before):
        return dict(info, status='retain_current_direction')
    train[:, 6:12] = B @ g
    test[:, 6:12] = V @ g
    return dict(info, status='offline_candidate')
