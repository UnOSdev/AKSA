"""Area coverage of the search flights, computed from the PX4 ULogs (pyulog).

For every 0.2 s sample in Offboard the camera footprint (nadir camera, HFOV 1.396 rad, 4:3 image,
body-fixed, from EKF position and attitude) is projected onto flat ground (NED z = 0) and the
1 m cells of the search area (NED x 100..400, y -150..150) inside it are marked seen. Terrain relief
(<= 3 m) and tree cover are ignored, so this is geometric coverage, not "target visible".
Two variants: any view, and only views within 20 deg of straight down (where the thermal
detector was measured to work, see README section 2).
Camera models (column `camera`): `body` = camera fixed to the airframe (flights before the gimbal);
`gimbal` = the camera on the roll/pitch gimbal in nadir mode (from 2026-12-02). The ULogs do not hold the
gimbal joints (Gazebo joints driven by aksa_bringup/gimbal_controller.py), so the joint angles are rebuilt
from the logged attitude with the controller's own rule (nadir, joint limit 1.15 rad); the real joints
followed it within ~1 deg median, 4 deg max (test_results/11_gimbal_spike). Gimbal flights are also scored
with the `body` model, to show the difference on the same flight.
usage: coverage.py [out.csv]
"""
import glob, gzip, os, shutil, sys, tempfile
import numpy as np
from pyulog import ULog

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FLIGHTS = [  # id, date, log, scenario
    ('A', '2026-11-30', '18_35_19', 'aksa_forest'), ('C', '2026-11-30', '18_51_11', 'aksa_forest'),
    ('E', '2026-11-30', '21_10_50', 'aksa_forest'), ('Y1', '2026-12-01', '14_52_51', 'aksa_forest'),
    ('Y2', '2026-12-01', '15_19_04', 'aksa_forest'), ('U1', '2026-12-01', '16_03_04', 'aksa_forest_unseen'),
    ('M1', '2026-12-02', '06_35_57', 'aksa_forest_mixed'),
    # final runs on the finished system, gimbal camera (test_results/21_final_scenarios)
    ('F1', '2026-12-17', '12_15_07', 'aksa_forest', 'gimbal'),
    ('F2', '2026-12-17', '12_26_32', 'aksa_forest_unseen', 'gimbal'),
    ('F3', '2026-12-17', '12_37_58', 'aksa_forest_mixed', 'gimbal')]
GIMBAL_LIMIT = 1.15  # rad, aksa_bringup/gimbal_controller.py LIMIT
FLU = np.diag([1.0, -1.0, -1.0])  # body FRD <-> Gazebo body FLU
X0, X1, Y0, Y1 = 100, 400, -150, 150
HALF_U = np.tan(1.396 / 2)
HALF_V = HALF_U * 960 / 1280
CHECKPOINTS = (135, 270, 450)  # s after Offboard start (one pass is ~134 s)
DT = 0.2


def load(path):
    tmp = tempfile.mktemp(suffix='.ulg')
    with gzip.open(path) as f, open(tmp, 'wb') as g:
        shutil.copyfileobj(f, g)
    u = ULog(tmp, ['vehicle_local_position', 'vehicle_attitude', 'vehicle_status'])
    os.remove(tmp)
    return {d.name: d.data for d in u.data_list}


def dcm(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def gimbal_in_body(R):
    """Camera rotation relative to the body (FRD), gimbal in nadir mode, as gimbal_controller.joint_angles."""
    d = FLU @ (R.T @ np.array([0.0, 0.0, 1.0]))  # straight down, in body FLU
    theta = np.clip(np.arcsin(np.clip(-d[0], -1, 1)), -GIMBAL_LIMIT, GIMBAL_LIMIT)
    phi = np.clip(np.arctan2(d[1], -d[2]), -GIMBAL_LIMIT, GIMBAL_LIMIT)
    cr, sr, cp, sp = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])  # roll joint (outside), about the nose
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])  # pitch joint (inside), about the left axis
    return FLU @ rx @ ry @ FLU  # back to FRD


def run(path, camera='body'):
    d = load(path)
    st, lp, at = d['vehicle_status'], d['vehicle_local_position'], d['vehicle_attitude']
    off = st['timestamp'][st['nav_state'] == 14]
    t0 = off[0]
    tl, ta = lp['timestamp'] / 1e6, at['timestamp'] / 1e6
    gx, gy = np.meshgrid(np.arange(X0, X1) + .5, np.arange(Y0, Y1) + .5, indexing='ij')
    seen = np.zeros(gx.shape, bool)
    seen20 = np.zeros(gx.shape, bool)
    out, nxt = {}, list(CHECKPOINTS)
    tmax = min(st['timestamp'][-1] / 1e6, t0 / 1e6 + max(CHECKPOINTS))
    t = t0 / 1e6
    while t < tmax:
        p = [np.interp(t, tl, lp[k]) for k in ('x', 'y', 'z')]
        i = min(np.searchsorted(ta, t), len(ta) - 1)
        R = dcm([at['q[%d]' % k][i] for k in range(4)])
        if camera == 'gimbal':
            R = R @ gimbal_in_body(R)  # camera frame (same axes as the body at zero joints) -> NED
        if p[2] < -5:  # airborne
            x0, x1 = int(max(X0, p[0] - 120)) - X0, int(min(X1, p[0] + 120)) - X0
            y0, y1 = int(max(Y0, p[1] - 120)) - Y0, int(min(Y1, p[1] + 120)) - Y0
            if x1 > x0 and y1 > y0:
                dn = np.stack([gx[x0:x1, y0:y1] - p[0], gy[x0:x1, y0:y1] - p[1],
                               np.full(gx[x0:x1, y0:y1].shape, -p[2])])
                b = np.tensordot(R.T, dn, axes=(1, 0))  # body FRD: forward, right, down
                ok = b[2] > 1e-3
                with np.errstate(divide='ignore', invalid='ignore'):
                    inside = ok & (np.abs(b[1] / b[2]) <= HALF_U) & (np.abs(b[0] / b[2]) <= HALF_V)
                seen[x0:x1, y0:y1] |= inside
                tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))  # optical axis vs vertical
                if tilt <= 20:
                    seen20[x0:x1, y0:y1] |= inside
        t += DT
        while nxt and t - t0 / 1e6 >= nxt[0]:
            out[nxt.pop(0)] = (seen.mean() * 100, seen20.mean() * 100)
    out['end'] = (seen.mean() * 100, seen20.mean() * 100, t - t0 / 1e6)
    return out


if __name__ == '__main__':
    rows = ['flight,scenario,seconds_in_offboard,' + ','.join(
        'cov%d_any,cov%d_within20deg' % (c, c) for c in CHECKPOINTS) + ',camera']
    print('| flight | scenario | camera model | after 135 s (any / <=20 deg) | after 270 s | after 450 s |\n'
          '|---|---|---|---|---|---|')
    for fid, date, log, scen, *cam in FLIGHTS:
        for camera in (['gimbal', 'body'] if cam == ['gimbal'] else ['body']):
            r = run(os.path.join(ROOT, 'flight_logs', date, log + '.ulg.gz'), camera)
            cells = [r.get(c, r['end'][:2]) for c in CHECKPOINTS]
            print('| %s | %s | %s | %s |' % (fid, scen, camera, ' | '.join('%.1f%% / %.1f%%' % c[:2] for c in cells)),
                  flush=True)
            rows.append('%s,%s,%.0f,%s,%s' % (fid, scen, r['end'][2], ','.join('%.1f,%.1f' % c[:2] for c in cells),
                                              camera))
    open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'coverage.csv'), 'w').write('\n'.join(rows) + '\n')
