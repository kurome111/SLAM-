#!/usr/bin/env python3
"""Score the ch13 VINS EuRoC results and fuse depth using the optimized poses."""
import argparse
import csv
from dataclasses import dataclass
import json
import os
from pathlib import Path
import sys
from time import perf_counter

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

ROOT = Path(os.environ.get('CH13_PROJECT', str(Path(__file__).resolve().parents[2])))
sys.path.insert(0, str(ROOT/'tools'))
import evaluate_euroc as evaluation


def poses(p, q):
    result = np.repeat(np.eye(4)[None,:,:], len(p), axis=0)
    result[:, :3, :3] = Rotation.from_quat(q).as_matrix()
    result[:, :3, 3] = p
    return result


def read_vio(path):
    a = np.loadtxt(path, delimiter=',', usecols=range(8), ndmin=2)
    t, index = np.unique(a[:,0]*1e-9, return_index=True)
    a = a[index]
    return t, poses(a[:,1:4], a[:,[5,6,7,4]])


def corrected_trajectory(t, raw, graph):
    graph=Path(graph)
    if not graph.is_file() or not graph.stat().st_size:
        return raw.copy(),np.asarray([t[0]]),np.eye(4)[None],0
    g = np.loadtxt(graph, ndmin=2)
    gt, index = np.unique(g[:,1], return_index=True)
    g = g[index]
    before = poses(g[:,2:5], g[:,[9,10,11,8]])
    after = poses(g[:,5:8], g[:,[13,14,15,12]])
    dc = after @ np.linalg.inv(before)
    shifted = np.clip(t, gt[0], gt[-1])
    trans = np.stack([np.interp(shifted, gt, dc[:,i,3]) for i in range(3)], axis=-1)
    rotation = Slerp(gt-gt[0], Rotation.from_matrix(dc[:,:3,:3]))(shifted-gt[0]) if len(gt)>1 else Rotation.from_matrix(np.repeat(dc[:,:3,:3],len(t),axis=0))
    result = poses(trans, rotation.as_quat()) @ raw
    kf = np.searchsorted(t, gt)
    kf = np.clip(kf, 1, len(t)-1)
    kf -= (abs(t[kf-1]-gt) < abs(t[kf]-gt)).astype(int)
    matching = abs(t[kf]-gt)<1e-4
    result[kf[matching]] = after[matching]
    return result, gt, dc, int(np.count_nonzero(g[:,16] >= 0))


def write_tum(path, t, trajectory):
    quat = Rotation.from_matrix(trajectory[:,:3,:3]).as_quat()
    np.savetxt(path, np.column_stack([t, trajectory[:,:3,3], quat]), fmt='%.9f')


def score(t, trajectory, t_truth, truth):
    pairs, aligned, ate, rpe_trans, rpe_rot, details = evaluation.evaluate(t, trajectory, t_truth, truth, .01, 1.0)
    # Never score a relative interval crossing a missing-pose gap.
    times=details['matched_times']; matched_gt=details['matched_gt']
    rt,rp,rr=[],[],[]
    for first in range(len(times)):
        second=int(np.searchsorted(times,times[first]+1.0))
        if second>=len(times):break
        if abs(times[second]-times[first]-1.0)>.1 or np.any(np.diff(times[first:second+1])>.35):continue
        delta=np.linalg.inv(np.linalg.inv(matched_gt[first])@matched_gt[second])@(np.linalg.inv(aligned[first])@aligned[second])
        rt.append(times[first]);rp.append(np.linalg.norm(delta[:3,3]));rr.append(np.degrees(evaluation.rotation_angle(delta[:3,:3])))
    rpe_trans=evaluation.statistics(rp) if rp else None
    rpe_rot=evaluation.statistics(rr) if rr else None
    details.update(rpe_times=np.asarray(rt),rpe_translation_errors=np.asarray(rp),rpe_rotation_errors=np.asarray(rr))
    ids = np.asarray(pairs)[:,0]
    rot, shift = evaluation.rigid_alignment(trajectory[ids,:3,3], details['matched_gt'][:,:3,3])
    metrics = {'poses':len(t), 'associated':len(pairs), 'fully_aligned_ate_m':ate['rmse'],
               'ate_m':ate, 'rpe_1s_translation_m':rpe_trans, 'rpe_1s_rotation_deg':rpe_rot,
               'max_pose_gap_s':float(np.diff(t).max()), 'pose_span_s':float(t[-1]-t[0])}
    return metrics, aligned, details, rot, shift


def voxel_avg(points, colors, size):
    key = np.floor(points/size).astype(np.int32)
    keys, index, inv, num = np.unique(key, axis=0, return_index=True, return_inverse=True, return_counts=True)
    xyz = np.column_stack([np.bincount(inv, weights=points[:,d])/num for d in range(3)])
    intensity = np.bincount(inv, weights=colors)/num
    return xyz, intensity, num


def write_ply(path, xyz, gray):
    v = np.empty(len(xyz),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),
                                ('red','u1'),('green','u1'),('blue','u1')])
    for i, k in enumerate(('x','y','z')):
        v[k]=xyz[:,i]
    for k in ('red','green','blue'):
        v[k]=np.clip(gray, 0, 255).astype(np.uint8)
    with path.open('wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\n'
                 f'element vertex {len(v)}\nproperty float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode())
        v.tofile(f)


def sparse(frame_data, t, graph_t, delta, rot, shift):
    mat = np.loadtxt(frame_data, delimiter=',', skiprows=1, ndmin=2)
    point_ts = mat[:,0]*1e-9
    uniq_t, inverse = np.unique(point_ts, return_inverse=True)
    clipped = np.clip(uniq_t,graph_t[0],graph_t[-1])
    trans = np.stack([np.interp(clipped,graph_t,delta[:,i,3]) for i in range(3)],axis=-1)
    rots = Slerp(graph_t-graph_t[0],Rotation.from_matrix(delta[:,:3,:3]))(clipped-graph_t[0])
    pp = np.einsum('nij,nj->ni',rots.as_matrix()[inverse],mat[:,2:5])+trans[inverse]
    pp=pp @ rot.T + shift
    good=np.isfinite(pp).all(axis=1) & (np.abs(pp)<40).all(axis=1)
    xyz, _, _=voxel_avg(pp[good],np.full(np.count_nonzero(good),120.),.06)
    return xyz


DENSE_SETTINGS = {'voxel_m':.055,'min_depth':.4,'max_depth':5.0,'frame_spacing_s':.55}


@dataclass
class DenseReconstruction:
    points: np.ndarray
    gray: np.ndarray
    processing_s: float
    candidate_points: int
    confirmed_points: int


def dense(data, pose_t, body_pose, rot, shift, settings):
    maps, stamps, _ = dense_modes(data, pose_t, body_pose, rot, shift, settings, ("legacy",))
    legacy = maps["legacy"]
    return legacy.points, legacy.gray, len(stamps)


def stereo_rectification(data):
    def cal(i):
        y = yaml.safe_load((data/f'cam{i}/sensor.yaml').read_text())
        fx,fy,cx,cy=y['intrinsics']
        k=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
        return k,np.asarray(y['distortion_coefficients']),np.asarray(y['T_BS']['data']).reshape(4,4)
    k0,d0,b0=cal(0)
    k1,d1,b1=cal(1)
    right_from_left=np.linalg.inv(b1) @ b0
    imsize=(752,480)
    small=(376,240)
    lrect,rrect,p0,p1,_,_,_=cv2.stereoRectify(
        k0,d0,k1,d1,imsize,right_from_left[:3,:3],right_from_left[:3,3],
        flags=cv2.CALIB_ZERO_DISPARITY,alpha=0,newImageSize=small)
    rectify_maps=[cv2.initUndistortRectifyMap(k,d,r,p,small,cv2.CV_16SC2)
          for k,d,r,p in ((k0,d0,lrect,p0),(k1,d1,rrect,p1))]
    return small, rectify_maps, p0, abs(p1[0,3]), lrect, b0


def stereo_files(data):
    datafiles=[]
    for i in (0,1):
        with (data/f'cam{i}/data.csv').open() as fcsv:
            datafiles.append({int(row[0]):row[1] for row in csv.reader(fcsv)
                              if row and not row[0].startswith('#')})
    return datafiles


def read_rectified_stereo(data, datafiles, rectify_maps, stamp):
    images = []
    for camera in (0, 1):
        image_path = data / f"cam{camera}/data" / datafiles[camera][stamp]
        pixels = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if pixels is None:
            raise OSError(f"无法读取双目图像：{image_path}")
        images.append(cv2.remap(pixels, *rectify_maps[camera], cv2.INTER_LINEAR))
    return images


def backproject(us, vs, z, projection):
    x = (us - projection[0, 2]) * z / projection[0, 0]
    y = (vs - projection[1, 2]) * z / projection[1, 1]
    return np.column_stack((x, y, z))


def dense_modes(data, pose_t, body_pose, rot, shift, settings, modes, *,
                selected_stamps=None, model_depth=None):
    """Fuse depth for the selected modes using identical frame poses and geometry."""
    from euroc.depth_consistency import DepthConfirmation

    small, rectify_maps, p0, fx_baseline, lrect, b0 = stereo_rectification(data)
    window=5
    sgbm=cv2.StereoSGBM_create(minDisparity=0,numDisparities=64,blockSize=window,
        P1=8*window**2,P2=32*window**2,uniquenessRatio=10,speckleWindowSize=40,
        speckleRange=2,mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
    datafiles = stereo_files(data)
    times=np.array(sorted(datafiles[0].keys()&datafiles[1].keys()),np.int64)
    if not len(times):
        raise ValueError("没有同步双目帧")
    remaining = None if selected_stamps is None else set(selected_stamps)
    v,u=np.mgrid[0:small[1]:3,0:small[0]:3]
    by_mode = {mode: [] for mode in modes}
    processing = dict.fromkeys(modes, 0.0)
    stamps = []
    matching_s = 0.0
    candidate_points = confirmed_points = 0
    if "edge_consistency" in modes:
        confirmation = DepthConfirmation(p0, fx_baseline, settings["min_depth"], settings["max_depth"])
        original_from_rectified = np.eye(4)
        original_from_rectified[:3, :3] = lrect.T
        if not np.all(np.isfinite(body_pose)):
            raise ValueError("轨迹中有无效位姿")
    next_t=-np.inf
    for i,t in enumerate(pose_t):
        if remaining is not None and not remaining:
            break
        if remaining is None and t<next_t:
            continue
        nearest=np.searchsorted(times,t*1e9)
        bounds=times[max(0,nearest-1):min(len(times),nearest+1)]
        tk=int(min(bounds,key=lambda e:abs(e-t*1e9)))
        if abs(tk*1e-9-t)>0.002:
            continue
        if remaining is not None:
            if tk not in remaining:
                continue
            remaining.remove(tk)
        start = perf_counter()
        left,right=read_rectified_stereo(data, datafiles, rectify_maps, tk)
        dl=sgbm.compute(left,right).astype(np.float32)/16
        dr=sgbm.compute(np.ascontiguousarray(right[:,::-1]),np.ascontiguousarray(left[:,::-1]))[:,::-1].astype(np.float32)/16
        disp=dl[v,u]
        look=np.rint(u-disp).astype(int)
        good=(disp>0)&(look>=0)&(look<small[0])
        good &= abs(dr[v,np.clip(look,0,small[0]-1)]-disp)<=1.0
        good &= (disp>=fx_baseline/settings['max_depth']) & (disp<=fx_baseline/settings['min_depth'])
        if np.count_nonzero(good)<30 and remaining is None:
            matching_s += perf_counter() - start
            continue
        us, vs = u[good], v[good]
        z=fx_baseline/disp[good]
        cloud=backproject(us, vs, z, p0)
        original=cloud @ lrect
        world_cam=body_pose[i] @ b0
        xyz=original @ world_cam[:3,:3].T+world_cam[:3,3]
        xyz=xyz @ rot.T + shift
        gray = left[vs, us]
        matching_s += perf_counter() - start
        for mode in modes:
            start = perf_counter()
            mode_xyz, mode_gray = xyz, gray
            if mode == "fast_foundation_stereo":
                depth = model_depth(tk)
                if depth.shape != left.shape or depth.dtype.kind != "f":
                    raise ValueError(f"模型深度须为 {left.shape} 的浮点数组，帧 {tk}")
                z_model = depth[v, u]
                valid = np.isfinite(z_model) & (z_model >= settings["min_depth"])
                valid &= z_model <= settings["max_depth"]
                model_u, model_v, z_model = u[valid], v[valid], z_model[valid]
                # Only use pixels whose predicted correspondence is in the right image.
                visible = model_u - fx_baseline / z_model >= 0
                model_u, model_v, z_model = model_u[visible], model_v[visible], z_model[visible]
                model_cloud = backproject(model_u, model_v, z_model, p0) @ lrect
                model_world = model_cloud @ world_cam[:3, :3].T + world_cam[:3, 3]
                mode_xyz, mode_gray = model_world @ rot.T + shift, left[model_v, model_u]
            elif mode == "edge_consistency":
                keep, candidates, confirmed = confirmation.filter(
                    cloud, dl, dr, us, vs, world_cam @ original_from_rectified)
                candidate_points += candidates
                confirmed_points += confirmed
                mode_xyz, mode_gray = xyz[keep], gray[keep]
            if len(mode_xyz):
                frame_points, frame_gray, _ = voxel_avg(mode_xyz, mode_gray, settings["voxel_m"])
                by_mode[mode].append((frame_points, frame_gray))
            processing[mode] += perf_counter() - start
        stamps.append(tk)
        next_t=t+settings['frame_spacing_s']
    if remaining:
        raise ValueError(f"{len(remaining)} 对指定图像缺少对应位姿，首个时间戳 {min(remaining)}")
    if not stamps:
        raise ValueError("没有符合建图条件的双目帧")
    results = {}
    for mode, frames in by_mode.items():
        start = perf_counter()
        if frames:
            frame_points, frame_gray = zip(*frames)
            points, gray, count = voxel_avg(
                np.concatenate(frame_points), np.concatenate(frame_gray), settings["voxel_m"])
            keep = count >= 2
            points, gray = points[keep], gray[keep]
        else:
            points, gray = np.empty((0, 3)), np.empty(0)
        processing[mode] += perf_counter() - start
        edge = mode == "edge_consistency"
        results[mode] = DenseReconstruction(points, gray, processing[mode],
                                            candidate_points if edge else 0,
                                            confirmed_points if edge else 0)
    return results, stamps, matching_s


def plot_maps(out, dense_xyz, sparse_xyz, traj, name):
    fig=plt.figure(figsize=(13.5,6.5),layout='constrained')
    for i,(xyz,label) in enumerate(((dense_xyz,'Stereo depth reconstruction'),(sparse_xyz,'VINS feature landmarks')),1):
        ax=fig.add_subplot(1,2,i,projection='3d')
        xyz=xyz[::max(1,len(xyz)//55000)]
        ax.scatter(*xyz.T,c=xyz[:,2],cmap='viridis',s=.65 if i==1 else 2.5,alpha=.65,rasterized=True)
        ax.plot(*traj.T,color='#ce442a',lw=1.8,label='VINS trajectory')
        ax.set_title(label)
        ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)')
        bounds=np.ptp(np.row_stack([xyz, traj]),axis=0)
        ax.set_box_aspect(np.maximum(bounds,.2))
        ax.view_init(elev=40,azim=130)
        ax.legend(loc='upper right')
    fig.suptitle(f'{name} | Stereo + IMU | Points colored by height', fontsize=16)
    fig.savefig(out/'map_preview.png', dpi=155)
    plt.close(fig)


def mode_result(out, truth_t, truth):
    t, raw=read_vio(out/'vio.csv')
    corrected,gt,dc,loops=corrected_trajectory(t,raw,out/'pose_graph/pose_graph.txt')
    raw_metrics,*_=score(t,raw,truth_t,truth)
    graph_metrics,aligned,details,rot,shift=score(t,corrected,truth_t,truth)
    meta=dict(row.split('=',1) for row in (out/'input.txt').read_text().splitlines())
    graph_available=(out/'pose_graph/pose_graph.txt').is_file() and (out/'pose_graph/pose_graph.txt').stat().st_size>0
    metrics={'raw':raw_metrics,'loop_corrected':graph_metrics,'pose_graph_available':bool(graph_available),'pose_graph_keyframes':len(gt) if graph_available else 0,
             'loop_constraints':loops,'input_pairs':int(meta['pairs']),'imu_published':int(meta['imu_published']),
             'input_end_delta_s':(int(meta['end_ns'])*1e-9-t[-1]),
             'large_pose_gaps':int(np.count_nonzero(np.diff(t)>.35))}
    write_tum(out/'trajectory_body_raw.tum',t,raw)
    write_tum(out/'trajectory_body_loop.tum',t,corrected)
    diag=out/'diagnostics';diag.mkdir(exist_ok=True)
    for label,tr in [('raw',raw),('loop',corrected)]:
        _,_,d,_,_=score(t,tr,truth_t,truth)
        rpe={round(float(stamp),6):(pe,re) for stamp,pe,re in zip(d['rpe_times'],d['rpe_translation_errors'],d['rpe_rotation_errors'])}
        with (diag/f'trajectory_error_{label}.csv').open('w') as stream:
            writer=csv.writer(stream);writer.writerow(['stamp_s','ate_position_m','rpe_1s_translation_m','rpe_1s_rotation_deg'])
            for stamp,err in zip(d['matched_times'],d['ate_errors']):
                a,b=rpe.get(round(float(stamp),6),('',''));writer.writerow([f'{stamp:.9f}',err,a,b])
    return metrics, t, corrected, aligned, details, rot, shift, gt, dc


def plot_trajectory(out,name,series,title="VINS-Fusion vs EuRoC ground truth (SE(3) alignment)"):
    fig,axes=plt.subplots(1,3,figsize=(14,4.4),layout='constrained')
    truth=next(iter(series.values()))[1]['matched_gt'][:,:3,3]
    for ax,(i,j) in zip(axes[:2],((0,1),(0,2))):
        ax.plot(truth[:,i],truth[:,j],c='#424c56',ls='--',lw=1.3,label='Ground truth')
        for k,(aligned,details) in series.items():
            xyz=aligned[:,:3,3]
            if np.max(np.linalg.norm(xyz, axis=1)) > 100:
                ax.plot([],[],label=f'{k} (diverged, see error plot)')
            else:
                ax.plot(xyz[:,i],xyz[:,j],lw=1.3,label=k)
        ax.set(xlabel='XYZ'[i]+' (m)',ylabel='XYZ'[j]+' (m)',aspect='equal')
        ax.grid(alpha=.24)
    axes[0].legend(fontsize=8)
    t0=min(details['matched_times'][0] for _,details in series.values())
    for k,(_,details) in series.items():
        axes[2].plot(details['matched_times']-t0,details['ate_errors'],lw=1.15,label=k)
    axes[2].set(xlabel='Time (s)',ylabel='Absolute position error (m)')
    axes[2].grid(alpha=.24)
    if max(float(np.max(d['ate_errors'])) for _,d in series.values()) > 100:
        axes[2].set_yscale('log')
    fig.suptitle(f'{name} | {title}', fontsize=15)
    fig.savefig(out/'trajectory.png',dpi=160)
    plt.close(fig)


def main():
    pa=argparse.ArgumentParser(description=__doc__)
    pa.add_argument('name')
    pa.add_argument('--maps',action='store_true')
    pa.add_argument('--run-root',type=Path,default=Path(__file__).resolve().parent)
    args=pa.parse_args()
    cv2.setNumThreads(1)
    out=args.run_root.resolve()/args.name
    data=ROOT/args.name/'mav0'
    truth_t,truth=evaluation.read_euroc_groundtruth(data/'state_groundtruth_estimate0/data.csv',np.eye(4))
    imu=mode_result(out/'imu',truth_t,truth)
    metrics={'dataset':args.name,'imu':imu[0]}
    series={'Stereo + IMU':(imu[3],imu[4])}
    if (out/'stereo/input.txt').is_file() and (out/'stereo/pose_graph/pose_graph.txt').is_file():
        stereo=mode_result(out/'stereo',truth_t,truth)
        metrics['stereo']=stereo[0]
        series['Stereo only']=(stereo[3],stereo[4])
        # Exact common observation times, no trajectory-scale fitting.
        times, ii, si=np.intersect1d(imu[1],stereo[1],return_indices=True)
        within_truth=(times>=truth_t[0])&(times<=truth_t[-1])
        times=times[within_truth]
        metrics['common_poses']=len(times)
        metrics['common_time_s']=[float(times[0]),float(times[-1])]
        for mode_name,result,idx in (('imu',imu,ii),('stereo',stereo,si)):
            idx=idx[within_truth]
            raw=read_vio(out/mode_name/'vio.csv')[1]
            metrics[mode_name]['common_raw_ate_m']=score(times,raw[idx],truth_t,truth)[0]['fully_aligned_ate_m']
            metrics[mode_name]['common_time_ate_m']=score(times,result[2][idx],truth_t,truth)[0]['fully_aligned_ate_m']
    plot_trajectory(out,args.name,series)
    if args.maps:
        sp=sparse(out/'imu/landmarks.csv',imu[1],imu[7],imu[8],imu[5],imu[6])
        write_ply(out/'vins_sparse_map.ply',sp,np.full(len(sp),160.))
        settings=DENSE_SETTINGS
        xyz,gray,frames=dense(data,imu[1],imu[2],imu[5],imu[6],settings)
        write_ply(out/'stereo_dense_map.ply',xyz,gray)
        metrics['map']={**settings,'frames':frames,'dense_voxels':len(xyz),'sparse_voxels':len(sp)}
        plot_maps(out,xyz,sp,imu[3][:,:3,3],args.name)
    else:
        prior=out/'metrics.json'
        if prior.is_file():
            old=json.loads(prior.read_text())
            if 'map' in old:
                metrics['map']=old['map']
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    for mode in ('imu','stereo'):
        if mode not in metrics:continue
        m=metrics[mode];raw=m['raw']['ate_m']['rmse']
        graph=m['loop_corrected']['ate_m']['rmse']
        correction=f'，回环图轨迹 ATE={graph:.4f} m' if m.get('pose_graph_available') else '，本次无回环图'
        print(f'{args.name} / {mode}: 原始 VIO ATE={raw:.4f} m{correction}；指标已写入 {out}/metrics.json',flush=True)

if __name__=='__main__':
    main()
