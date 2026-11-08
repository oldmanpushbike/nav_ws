"""Role-explicit geometric relocalization. Never emits motion commands.

Gates reject known-bad candidates; consistency alone does NOT prove the
candidate is geometrically correct, but the yaw-sweep matcher uses direct
geometry overlap rather than FPFH correspondence matching (which collapsed
to ~0.05 fitness on this indoor scene).
 The scan and map are assumed gravity-aligned (leveled bundle: floor Z=0).
"""
import numpy as np
import open3d as o3d

REG = o3d.pipelines.registration
TP2P = reg_trans = REG.TransformationEstimationPointToPoint


def rot_z(deg):
    rad = np.radians(deg)
    return np.array([[np.cos(rad), -np.sin(rad), 0],
                     [np.sin(rad),  np.cos(rad), 0],
                     [0, 0, 1]], np.float64)


def evaluate(source, target, initial, inlier, iters=60):
    r = REG.registration_icp(source, target, inlier, initial, TP2P(),
                             REG.ICPConvergenceCriteria(max_iteration=iters))
    if not np.isfinite(r.transformation).all():
        return None, 0.0, 1e9, 0
    return r.transformation, float(r.fitness), float(r.inlier_rmse), len(r.correspondence_set)


def search(scan, target, target_features=None, dense_target=None,
           yaw_step_deg=7.5, coarse_voxel=0.3, fine_voxel=0.15):
    """Full-space gravity-aligned candidates for a leveled map.

    Only yaw + translation is searched; roll/pitch stays as captured, so a
    tilted scan is scored lower instead of silently rotated upright.
    """
    if len(scan.points) < 100:
        raise ValueError('有效扫描点不足100，无法自动重定位')
    map_coarse = target if target_features is None else target
    src_c = scan.voxel_down_sample(coarse_voxel)
    dst_c = map_coarse.voxel_down_sample(coarse_voxel)
    # Two-phase yaw sweep: coarse 15-degree pass to rank hypotheses, then
    # 3-degree refinement around the top candidates. Full 7.5-degree sweeps
    # on an 8-frame window took several minutes and stalled the status panel.
    candidates = []
    for yaw in np.arange(0.0, 360.0, 15.0):
        t0 = np.eye(4); t0[:3, :3] = rot_z(yaw)
        t, fit, rmse, n = evaluate(src_c, dst_c, t0, inlier=1.0, iters=30)
        if t is None or np.linalg.norm(t[:3, 3]) > 40:
            continue
        candidates.append((fit, rmse, t))
    candidates.sort(reverse=True)
    sweep = [(0.0, 15.0)]
    for fit0, rmse0, t0 in candidates[:4]:
        yaw0 = float(np.degrees(np.arctan2(t0[1, 0], t0[0, 0])))
        sweep = [(yaw0 - 15.0, 15.0), (yaw0 + 7.5, 0.0)]
        break
    best = None
    for yaw0, span in sweep:
        for yaw in np.arange(yaw0 - span, yaw0 + span + 0.1, 3.0):
            t0 = np.eye(4); t0[:3, :3] = rot_z(yaw)
            t, fit, rmse, n = evaluate(src_c, dst_c, t0, inlier=1.0, iters=50)
            if t is None or np.linalg.norm(t[:3, 3]) > 40:
                continue
            if fit >= 0.6 and (best is None or fit > best['fitness']):
                t_fine, fit2, rmse2, n2 = evaluate(
                    scan.voxel_down_sample(fine_voxel),
                    (dense_target if dense_target is not None else target).voxel_down_sample(fine_voxel),
                    t, inlier=0.25, iters=80)
                if t_fine is None or np.linalg.norm(t_fine[:3, 3]) > 40:
                    continue
                cand = dict(transform=t_fine, fitness=fit2, rmse=rmse2,
                            correspondences=n2,
                            tilt=float(np.arccos(np.clip(t_fine[2, 2], -1, 1))))
                if best is None or cand['fitness'] > best['fitness']:
                    best = cand
    if best is None:
        raise ValueError('yaw扫描未发现可用候选')
    return best


def acceptable(candidate):
    return (np.isfinite(candidate['transform']).all()
            and candidate['fitness'] >= 0.8 and candidate['rmse'] <= 0.12
            and candidate['correspondences'] >= 100
            and candidate['tilt'] <= np.deg2rad(20))


def consistent(a, b):
    delta = np.linalg.inv(a) @ b
    angle = np.arccos(np.clip((np.trace(delta[:3, :3]) - 1) / 2, -1, 1))
    return np.linalg.norm(delta[:3, 3]) < 0.25 and angle < np.deg2rad(5)
