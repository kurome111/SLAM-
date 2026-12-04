#!/usr/bin/env python3
"""Summarize actually recorded diagnostics; absent measurements stay absent."""
import csv
import html
import json
import math
from pathlib import Path
import statistics

FILES={
 'frontend': [('left_features','count'),('retention_ratio','ratio'),('stereo_ratio','ratio'),('grid_8x6_coverage','ratio'),
              ('fb_error_p95_px','px'),('tracking_ms','ms'),('callback_to_tracking_start_ms','ms')],
 'backend': [('solver_iterations','count'),('solver_ms','ms'),('visual_whitened_norm_p95','whitened'),
             ('imu_whitened_norm_p50','whitened'),('latest_imu_rotation_residual_small_angle_rad','rad'),
             ('latest_imu_position_residual_m','m'),('latest_imu_velocity_residual_m_s','m/s'),('diagnostic_ms','ms')],
 'geometry': [('rejected_ratio','ratio'),('positive_depth_ratio','ratio'),('mean_track_reprojection_p95_normalized','normalized')],
 'imu_input':[('dt_s','s')],
 'stereo_sync':[('absolute_stereo_skew_s','s')],
 'depth':[('acceptance_ratio','ratio'),('consistency_rejection_ratio','ratio'),('uncertainty_rejection_ratio','ratio'),('obstacles','count'),('odom_tf','boolean'),('plane_fitted','boolean')],
 'mapping':[('elapsed_ms','ms'),('rebuild_ms','ms'),('missing_poses','count'),('waiting_for_pose','count'),('dropped_pending','count'),('archive_bytes','bytes'),('projected_scans','count'),('replayed_scans','count')],
 'trajectory_error_raw':[('ate_position_m','m'),('rpe_1s_translation_m','m'),('rpe_1s_rotation_deg','deg')],
 'trajectory_error_loop':[('ate_position_m','m'),('rpe_1s_translation_m','m'),('rpe_1s_rotation_deg','deg')],
}

def quantile(values,q):
    values=sorted(v for v in values if math.isfinite(v))
    if not values:return None
    p=(len(values)-1)*q;i=int(p)
    return values[i]+(values[min(i+1,len(values)-1)]-values[i])*(p-i)

def read_csv(path):
    if not path.is_file():return []
    rows=[]
    with path.open() as stream:
        for row in csv.DictReader(stream):
            numeric={}
            for k,v in row.items():
                try:numeric[k]=float(v)
                except (TypeError,ValueError):numeric[k]=float('nan')
            if 'evaluated_tracks' in numeric:
                n=numeric['evaluated_tracks'];numeric['rejected_ratio']=numeric['rejected_tracks']/n if n else float('nan')
                n=numeric['candidate_tracks'];numeric['positive_depth_ratio']=numeric['positive_depth_tracks']/n if n else float('nan')
            if 'stereo_skew_s' in numeric:numeric['absolute_stereo_skew_s']=abs(numeric['stereo_skew_s'])
            if 'accepted' in numeric:
                n=numeric.get('raw',0)
                for output,source in [('acceptance_ratio','accepted'),('consistency_rejection_ratio','consistency_rejected'),('uncertainty_rejection_ratio','uncertainty_rejected')]:numeric[output]=numeric.get(source,float('nan'))/n if n else float('nan')
            rows.append(numeric)
    return rows

def plot(path,title,series,origin=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(len(series),1,figsize=(11,max(2.1,1.8*len(series))),sharex=True,layout='constrained')
    import numpy as np
    axes=np.atleast_1d(axes)
    present=False
    all_times=[r.get('stamp_s',float('nan')) for rows,_,_ in series for r in rows]
    if origin is None:origin=min((t for t in all_times if math.isfinite(t)),default=0)
    for ax,(rows,columns,label) in zip(axes,series):
        for key in columns:
            points=[(r.get('stamp_s',float('nan'))-origin,r.get(key,float('nan'))) for r in rows]
            points=[(x,y) for x,y in points if math.isfinite(x) and math.isfinite(y)]
            if points:
                ax.plot(*zip(*points),label=key,lw=.9);present=True
        ax.set_ylabel(label);ax.grid(alpha=.2)
        if ax.lines:ax.legend(fontsize=7,loc='upper right')
        else:ax.text(.5,.5,'not recorded',transform=ax.transAxes,ha='center')
    axes[-1].set_xlabel('Time from first recorded sensor stamp (s)');fig.suptitle(title)
    fig.savefig(path,dpi=125);plt.close(fig)
    return present

def summarize_run(run):
    run=Path(run).resolve();plots=run/'plots';plots.mkdir(exist_ok=True)
    summary=[];sections=[];missing=[];events=[];integrity=[]
    modes=list(run.glob('V1_*/*/diagnostics'))
    if (run/'diagnostics').is_dir():modes.append(run/'diagnostics')
    for diag in sorted(modes):
        label=str(diag.parent.relative_to(run)); loaded={k:read_csv(diag/(k+'.csv')) for k in FILES}
        origin=min((r.get('stamp_s',float('inf')) for rows in loaded.values() for r in rows),default=0)
        imu_dt=[r.get('dt_s',float('nan')) for r in loaded['imu_input']]
        integrity.append({'run_mode':label,'nonpositive_imu_intervals':sum(math.isfinite(x) and x<=0 for x in imu_dt) if loaded['imu_input'] else None,
                          'stereo_sync_dropped_left':sum(r.get('dropped_left',0) for r in loaded['stereo_sync']) if loaded['stereo_sync'] else None,
                          'stereo_sync_dropped_right':sum(r.get('dropped_right',0) for r in loaded['stereo_sync']) if loaded['stereo_sync'] else None})
        for name,fields in FILES.items():
            rows=loaded[name]
            if not rows:missing.append(f'{label}/{name}.csv')
            for field,unit in fields:
                values=[r.get(field,float('nan')) for r in rows];values=[v for v in values if math.isfinite(v) and v>=0]
                if not values:continue
                summary.append(dict(run_mode=label,source=name,metric=field,unit=unit,samples=len(values),
                    mean=statistics.mean(values),median=quantile(values,.5),p95=quantile(values,.95),maximum=max(values)))
        slug=label.replace('/','-') or 'simulation'
        charts=[('frontend',[(loaded['frontend'],['left_features','right_features'],'count'),
                 (loaded['frontend'],['retention_ratio','stereo_ratio','grid_8x6_coverage'],'ratio'),
                 (loaded['frontend'],['fb_error_p95_px'],'px'),
                 (loaded['frontend'],['tracking_ms','callback_to_tracking_start_ms'],'ms')]),
                ('fusion',[(loaded['trajectory_error_raw'],['rpe_1s_translation_m'],'raw RPE m'),
                 (loaded['trajectory_error_raw'],['rpe_1s_rotation_deg'],'raw RPE deg'),
                 (loaded['backend'],['visual_whitened_norm_p95','imu_whitened_norm_p50'],'whitened'),
                 (loaded['backend'],['solver_ms'],'ms')]),
                ('bias',[(loaded['backend'],['bg_x','bg_y','bg_z'],'gyro bias rad/s'),
                         (loaded['backend'],['ba_x','ba_y','ba_z'],'accel bias m/s2')]),
                ('mapping',[(loaded['depth'],['acceptance_ratio','consistency_rejection_ratio','uncertainty_rejection_ratio'],'depth ratio'),
                           (loaded['mapping'],['waiting_for_pose','missing_poses','dropped_pending'],'scans'),
                           (loaded['mapping'],['elapsed_ms','rebuild_ms'],'map update ms')])]
        images=[]
        for suffix,series in charts:
            if any(rows for rows,_,_ in series):
                path=plots/f'{slug}-{suffix}.png';plot(path,label+' / '+suffix,series,origin);images.append(path.relative_to(run).as_posix())
        for source,key in [('frontend','fb_error_p95_px'),('backend','visual_whitened_norm_p95'),('backend','solver_ms')]:
            ordered=sorted((r for r in loaded[source] if math.isfinite(r.get(key,float('nan')))),key=lambda r:r[key],reverse=True)[:5]
            for r in ordered:events.append(dict(run_mode=label,stamp_s=r['stamp_s'],indicator=key,value=r[key],interpretation='candidate anomaly; inspect the synchronized image and other indicators'))
        sections.append((label,images))
    (run/'diagnostics_summary.json').write_text(json.dumps({'metrics':summary,'input_integrity':integrity,'not_recorded':missing,'notes':[
      'Whitened residuals are evaluated without the robust loss. They are not pixel errors or independent NIS tests.',
      'Geometry error uses normalized image coordinates and averages each track before quantiles; rejected tracks are included.',
      'CPU and replay timings do not establish real-time performance. Simulation callback delay excludes camera-to-DDS transport.',
      'Bias curves have no bias ground truth attached and do not measure bias accuracy.',
      'Trajectory RPE is attached to the start of a forward 1 s interval, excluding pose gaps greater than 0.35 s.'
    ]},ensure_ascii=False,indent=2))
    with (run/'diagnostics_summary.csv').open('w') as f:
        keys=['run_mode','source','metric','unit','samples','mean','median','p95','maximum'];w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(summary)
    with (run/'anomaly_candidates.csv').open('w') as f:
        keys=['run_mode','stamp_s','indicator','value','interpretation'];w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(events)
    metric_rows=[]
    for path in sorted(run.glob('V1_*/metrics.json')):
        data=json.loads(path.read_text())
        for mode in ['imu','stereo']:
            if mode not in data:continue
            m=data[mode]
            for kind in ['raw','loop_corrected']:
                if kind=='loop_corrected' and m.get('pose_graph_available') is False:continue
                v=m[kind];a=v['ate_m']['rmse'];p=v.get('rpe_1s_translation_m');r=v.get('rpe_1s_rotation_deg')
                metric_rows.append((path.parent.name,mode,kind,a,p['rmse'] if p else None,r['rmse'] if r else None))
    with (run/'trajectory_metrics.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['sequence','mode','trajectory','ate_rmse_m','rpe_1s_translation_rmse_m','rpe_1s_rotation_rmse_deg']);w.writerows(metric_rows)
    def esc(x):return html.escape(str(x))
    manifest=json.loads((run/'manifest.json').read_text()) if (run/'manifest.json').is_file() else {}
    short=manifest.get('arguments',{}).get('max_frames',0)
    content=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>ch13 实验报告</title>',
     '<style>body{max-width:1150px;margin:36px auto;padding:0 24px;font:16px/1.6 system-ui;color:#18212b}h1,h2{line-height:1.3}table{border-collapse:collapse;width:100%;font-size:14px}td,th{border:1px solid #d9dfe6;padding:8px;text-align:left}th{background:#edf2f6}img{width:100%;height:auto}code{background:#eef2f5;padding:2px 5px}a{color:#17649c}</style>',
     '<h1>ch13 实验报告</h1><p>运行目录 <code>'+esc(run)+'</code></p>',
     '<p>'+ ' · '.join(f'<a href="{name}">{label}</a>' for name,label in [('manifest.json','运行配置和完成状态'),('trajectory_metrics.csv','轨迹指标 CSV'),('diagnostics_summary.csv','诊断汇总 CSV'),('anomaly_candidates.csv','候选异常时间戳'),('resources.csv','CPU 与内存记录')] if (run/name).exists())+'</p>',
     '<p>先比较原始 VIO 的局部漂移，再查看回环后的全局结果。未记录的指标不会填成零；候选异常不等于已确定故障。</p>']
    if short:content.append(f'<p><strong>短回放检查</strong> 本次最多处理 {int(short)} 对图像，用于验收流程，不能作为完整序列精度结论。</p>')
    if metric_rows:
        content.append('<h2>轨迹精度</h2><table><tr><th>序列</th><th>模式</th><th>轨迹</th><th>ATE RMSE m</th><th>1 s RPE 平移 m</th><th>1 s RPE 旋转 deg</th></tr>')
        for values in metric_rows:content.append('<tr>'+''.join('<td>'+esc(f'{v:.5f}' if isinstance(v,float) else v if v is not None else '无有效样本')+'</td>' for v in values)+'</tr>')
        content.append('</table>')
    else:content.append('<p>本次没有可用真值评测，未生成 ATE/RPE。可在产物列表查看本次生成的文件。</p>')
    for label,images in sections:
        content.append('<h2>'+esc(label)+'</h2>')
        numeric=[x for x in summary if x['run_mode']==label]
        if numeric:
            content.append('<details><summary>诊断数值与样本数</summary><table><tr><th>指标</th><th>单位</th><th>样本数</th><th>均值</th><th>中位数</th><th>P95</th></tr>')
            for item in numeric:
                values=[item['metric'],item['unit'],item['samples'],f"{item['mean']:.5g}",f"{item['median']:.5g}",f"{item['p95']:.5g}"]
                content.append('<tr>'+''.join('<td>'+esc(v)+'</td>' for v in values)+'</tr>')
            content.append('</table></details>')
        for image in images:content.append('<img src="'+esc(image)+'" alt="逐帧诊断曲线">')
    content.append('<h2>产物</h2><ul>')
    for pattern in ['V1_*/trajectory.png','V1_*/map_preview.png','V1_*/replay.mp4','tsdf/*/dense_mesh.ply','output/dense_map.ply']:
        for p in sorted(run.glob(pattern)):
            rel=p.relative_to(run).as_posix();content.append('<li><a href="'+esc(rel)+'">'+esc(rel)+'</a></li>')
    content.append('</ul><h2>指标解释</h2><p>视觉残差为白化后的二维残差范数，不能当作像素误差；几何重投影误差使用归一化坐标。视觉和 IMU 曲线的维度与分位数不同，应看各自的变化，不能直接比较幅值。零偏曲线只表示估计变化，不代表准确度。离线耗时不代表实时处理能力。</p>')
    if missing:content.append('<details><summary>未记录的诊断文件</summary><pre>'+esc('\n'.join(missing))+'</pre></details>')
    content.append('</html>');(run/'report.html').write_text('\n'.join(content))
    return run/'report.html'
