"""只读离线分析 RS00 candump。不得用已下发的重力前馈回归重力增益。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import pinocchio as pin
import yaml


def read_can(path, ids):
    """每条记录包含时间、Kp、前馈、位置目标、测量角、速度、力矩、温度和状态。"""
    samples = [[] for _ in ids]
    commands = [[] for _ in ids]
    t0 = None
    for line in path.open():
        stamp, bus, frame = line.split()
        if bus != "can0":
            continue
        t = float(stamp.strip("()"))
        if t0 is None:
            t0 = t
        t -= t0
        addr, data = frame.split("#")
        a = int(addr, 16)
        kind = a >> 24
        motor = (a if kind == 1 else a >> 8) & 255
        if kind not in (1, 2, 21) or motor not in ids:
            continue
        i = ids.index(motor)
        if len(data) != 16:
            raise ValueError(f"invalid CAN frame: {frame}")
        if kind == 21:
            if int(data[:8], 16):
                break  # 首次详细故障后整段弃用
            continue
        u = np.array([int(data[j:j+4], 16) for j in range(0, 16, 4)])
        v = 2*u/65535 - 1
        if kind == 1:
            ff = ((a >> 8 & 65535)*2/65535-1)*14
            commands[i].append([t, u[2], ff, u[0]])
        elif a >> 16 & 255 != 128:
            break
        else:
            samples[i].append([t, v[0]*4*np.pi, v[1]*33, v[2]*14, u[3]/10])
    return [np.asarray(x).reshape(-1, n) for group, n in
            ((commands, 4), (samples, 5)) for x in group]


def windows(run, cfg, model):
    streams = read_can(run/'can0.log', cfg['motor_ids'])
    if any(len(s) == 0 for s in streams):
        return
    if any(np.any(np.diff(s[:, 0]) < 0) for s in streams):
        raise ValueError('CAN clock moved backwards')
    sign = np.array(cfg['joint_directions'])
    direction = np.array(cfg['gravity_model_joint_directions'])
    data = model.createData()
    model.gravity.linear = np.array(cfg['gravity_in_base_m_s2'])
    for t in range(int(min(s[-1, 0] for s in streams))):
        chunks = [s[np.searchsorted(s[:, 0], t):np.searchsorted(s[:, 0], t+1)] for s in streams]
        if any(len(s) < 180 or np.max(np.diff(np.r_[t, s[:, 0], t+1])) > .025 for s in chunks):
            continue
        cmd, fb = chunks[:6], chunks[6:]
        # 位置保持、目标不变、无重力前馈。手动拖动或阻尼模式不参与拟合。
        if any(np.min(c[:, 1]) <= 0 or np.max(abs(c[:, 2])) > .001 or
               np.ptp(c[:, 3]) > 1 for c in cmd):
            continue
        if any(np.ptp(x[:, 1]) > .005 or np.max(abs(x[:, 2])) > .05 or
               np.std(x[:, 3]) > .15 or np.max(x[:, 4]) >= 65 or
               np.max(abs(x[:, 3])) > 13.9 for x in fb):
            continue
        q = sign*np.array([x[:, 1].mean() for x in fb])
        tau = sign*np.array([x[:, 3].mean() for x in fb])
        qm = direction*q + cfg['gravity_model_joint_offsets_rad']
        if (np.any(q < cfg['pos_limits_min']) or np.any(q > cfg['pos_limits_max']) or
                np.any(qm < model.lowerPositionLimit) or np.any(qm > model.upperPositionLimit)):
            continue
        g = direction*pin.computeGeneralizedGravity(model, data, qm)
        yield t, np.r_[q, g, tau]


def cluster(rows):
    # 同一构型长时间保持只能投一票，防止按采样帧数给长录包过大权重。
    groups = []
    for row in rows:
        for group in groups:
            if np.max(abs(group[0][:6]-row[:6])) < .05:
                group.append(row)
                break
        else:
            groups.append([row])
    return np.array([np.median(group, axis=0) for group in groups]).reshape(-1, 18)


def identify(train, test, scales, global_scale):
    results = {}
    for i in range(6):
        x, y = train[:, 6+i], train[:, 12+i]
        z, w = test[:, 6+i], test[:, 12+i]
        result = results[f'J{i+1}'] = {'current_scale': scales[i],
            'training_span_Nm': float(np.ptp(x)) if len(x) else 0.}
        if len(x) < 8 or len(z) < 3:
            result['status'] = 'insufficient_poses'
            continue
        if min(x) > -.2 or max(x) < .2 or np.std(x) < .2 or np.ptp(z) < .2:
            result['status'] = 'insufficient_excitation'
            continue
        # 通过截距吸收常值偏差，实际控制器不注入该偏置。
        A = np.column_stack((x, np.ones_like(x)))
        weights = np.ones_like(x)
        for _ in range(12):
            slope, bias = np.linalg.lstsq(A*weights[:, None], y*weights, rcond=None)[0]
            r = y-slope*x-bias
            weights = np.sqrt(np.minimum(1., .10/np.maximum(abs(r), 1e-9)))
        rmse = lambda err: float(np.sqrt(np.mean(err**2)))
        old, new = rmse(w-z*scales[i]*global_scale), rmse(w-z*slope)
        loo = [np.polyfit(np.delete(x, j), np.delete(y, j), 1)[0] for j in range(len(x))]
        result.update(bias_Nm=float(bias), old_rmse_Nm=old, new_rmse_Nm=new)
        if (not 0 < slope <= 1.2 or max(abs(np.array(loo)-slope)) > .1 or
                abs(bias) > .2 or new >= old*.95 or new > .25):
            result['status'] = 'rejected'
        else:
            result.update(status='offline_candidate', candidate_scale=float(slope/global_scale))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--validation', type=Path, nargs='+', default=[])
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True, help='待比较的当前电机配置')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--estimate-tilt', action='store_true', help='联合估计基座重力方向')
    args = parser.parse_args()
    model = pin.buildModelFromUrdf(str(args.urdf))
    train, test, report = [], [], {}
    base = yaml.safe_load(args.config.read_text())['motor_can_node']['ros__parameters']
    if base.get('gravity_scale', 1.) <= 0:
        raise ValueError('positive gravity_scale required')
    settings = None
    seen = set()
    rows = []
    for run in args.runs + args.validation:
        if run.resolve() in seen:
            raise ValueError('duplicate run')
        seen.add(run.resolve())
        snapshot = run/'ground_master.urdf'
        if snapshot.exists() and snapshot.read_bytes() != args.urdf.read_bytes():
            raise ValueError('recorded model differs from supplied URDF')
        source = run/'runtime.yaml' if (run/'runtime.yaml').exists() else run/'motor_config.yaml'
        params = yaml.safe_load(source.read_text())
        cfg = params.get('/motor_can_node', params.get('motor_can_node'))['ros__parameters']
        if (cfg['motor_types'] != ['RS00']*6 or cfg['can_interfaces'] != ['can0'] or
                list(model.names)[1:] != cfg['joint_names'] or model.nq != 6 or
                len(set(cfg['motor_ids'])) != 6):
            raise ValueError('expected matching six-axis RS00 model and can0')
        keys = ('joint_directions', 'gravity_model_joint_directions',
                                   'gravity_model_joint_offsets_rad', 'gravity_in_base_m_s2')
        current = [cfg[k] for k in keys]
        if current != [base[k] for k in keys]:
            raise ValueError('configuration differs from recording')
        if settings is not None and current != settings:
            raise ValueError('incompatible gravity or encoder calibration across runs')
        settings = current
        validation = run in args.validation
        records = list(windows(run, cfg, model))
        report[str(run)] = len(records)
        for t, row in records:
            (test if validation else train).append(row)
            rows.append([run.name, validation, t, *row])
    train, test = cluster(train), cluster(test)
    test = np.array([v for v in test if not np.any(
        np.max(abs(train[:, :6]-v[:6]), axis=1) < .05)]).reshape(-1, 18)
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/'windows.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['run', 'validation', 'start_s'] +
                        [f'{k}{j}' for k in ['q_rad_', 'g_Nm_', 'effort_Nm_'] for j in range(1, 7)])
        writer.writerows(rows)
    direction = {'status': 'fixed'}
    if args.estimate_tilt:
        from gravity_direction import estimate
        direction = estimate(model, base, train, test)
    summary = dict(gravity_direction=direction, static_windows=report, training_poses=len(train), validation_poses=len(test),
                   axes=identify(train, test, base.get('gravity_joint_scales', [1.]*6),
                                 base.get('gravity_scale', 1.)))
    if direction['status'] == 'offline_candidate':
        # 全局重力方向也会改变未更新比例的轴，复核最终组合的逐轴残差。
        from gravity_direction import basis
        old_g = basis(model, test[:, :6], base) @ base['gravity_in_base_m_s2']
        scale = np.asarray(base.get('gravity_joint_scales', [1.]*6))*base.get('gravity_scale', 1.)
        proposed = np.array([a.get('candidate_scale', a['current_scale'])
                             for a in summary['axes'].values()])*base.get('gravity_scale', 1.)
        old = np.sqrt(np.mean((old_g*scale-test[:, 12:])**2, axis=0))
        new = np.sqrt(np.mean((test[:, 6:12]*proposed-test[:, 12:])**2, axis=0))
        summary['combined_validation'] = dict(old_rmse_Nm=old.tolist(), new_rmse_Nm=new.tolist(),
            status='offline_candidate' if np.all(new <= old+.02) and np.linalg.norm(new) <
            np.linalg.norm(old) else 'rejected')
    output = json.dumps(summary, indent=2, allow_nan=False)
    (args.out/'result.json').write_text(output+'\n')
    print(output)


if __name__ == '__main__':
    main()
