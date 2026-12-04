#!/usr/bin/env python3
"""ch13 unified run, report, and storage entry point."""
import argparse
import contextlib
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from zoneinfo import ZoneInfo

from mapping_depth_config import add_depth_mode_argument, resolve_depth_mode

PROJECT=Path(os.environ.get('CH13_PROJECT',str(Path(__file__).resolve().parents[1]))).resolve()
RESULTS=PROJECT/'results'
SEQUENCES=['V1_01_easy','V1_02_medium','V1_03_difficult']
GIB=2**30

def execute(cmd,**kwargs):
    print('+ '+' '.join(map(str,cmd)),flush=True)
    return subprocess.run(list(map(str,cmd)),check=True,**kwargs)

def free_space(path,minimum=2):
    path=Path(path)
    probe=path
    while not probe.exists():probe=probe.parent
    free=shutil.disk_usage(probe).free
    if free<minimum*GIB:raise RuntimeError(f'可用空间 {free/GIB:.2f} GiB，小于要求 {minimum:.2f} GiB。先运行 ./run.sh storage。')
    return free

def names(sequence):return SEQUENCES if sequence=='all' else [sequence]

def check(args):
    for package in ['cv2','numpy','scipy','matplotlib','yaml','rclpy','psutil']:
        __import__(package)
    app=PROJECT/'ros2_install/myslam/lib/myslam'
    for binary in ['euroc_vins_replay','vins_loop_fusion_node']:
        if not os.access(app/binary,os.X_OK):raise RuntimeError(f'缺少 {binary}，先运行 ./run.sh build')
    for seq in names(args.sequence):
        for sensor in ['cam0','cam1','imu0','state_groundtruth_estimate0']:
            if not (PROJECT/seq/'mav0'/sensor/'data.csv').is_file():raise RuntimeError(f'缺少数据 {seq}/mav0/{sensor}/data.csv')
    if args.video:
        for tool in ['gst-launch-1.0','gst-inspect-1.0']:
            if not shutil.which(tool):raise RuntimeError(f'缺少视频编码工具 {tool}')
        for element in ['rawvideoparse','videoconvert','x264enc','h264parse','mp4mux']:
            subprocess.run(['gst-inspect-1.0',element],check=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    free_space(args.output,args.min_free_gb)
    print('依赖、数据和磁盘检查通过。',flush=True)

def new_run(root,kind,args):
    root=Path(root).expanduser().resolve();root.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d-%H%M%S')
    run=Path(tempfile.mkdtemp(prefix=stamp+'-',dir=root))
    manifest={'schema':'ch13-run-v1','kind':kind,'status':'running','created_at':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
              'project':str(PROJECT),'run_dir':str(run),'pid':os.getpid(),'arguments':vars(args),'pinned':False,
              'outputs':{'report':'report.html','diagnostics':'diagnostics_summary.csv','trajectory_metrics':'trajectory_metrics.csv'}}
    manifest['arguments']={k:str(v) if isinstance(v,Path) else v for k,v in manifest['arguments'].items() if k!='func'}
    manifest['source_sha256']={}
    for p in [PROJECT/'vins_adapter/prepare_upstream.py',PROJECT/'vins_adapter/diagnostics.h',PROJECT/'tools/euroc/replay_vins_core.cpp',
              PROJECT/'tools/euroc/run_offline.py',PROJECT/'tools/euroc/analyze_euroc.py',PROJECT/'tools/euroc/render_replay.py']:
        if p.exists():manifest['source_sha256'][str(p.relative_to(PROJECT))]=hashlib.sha256(p.read_bytes()).hexdigest()
    import platform
    manifest['runtime']={'python':sys.version,'platform':platform.platform(),'cpu_count':os.cpu_count(),'ros_distro':os.environ.get('ROS_DISTRO')}
    (run/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    (run/'.active').write_text(str(os.getpid()))
    print(f'本次结果目录：{run}\n结束后查看：{run}/report.html',flush=True)
    return run,manifest

def finish(run,manifest,status,error=None):
    manifest.update(status=status,finished_at=datetime.now(ZoneInfo('Asia/Shanghai')).isoformat())
    if error:manifest['error']=str(error)
    (run/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    (run/'.active').unlink(missing_ok=True)
    RESULTS.mkdir(exist_ok=True)
    latest=RESULTS/('latest-'+manifest['kind'])
    if latest.is_symlink() or not latest.exists():
        tmp=latest.with_name(latest.name+'.tmp-'+str(os.getpid()));tmp.symlink_to(run,target_is_directory=True);tmp.replace(latest)

@contextlib.contextmanager
def run_lock(kind):
    RESULTS.mkdir(exist_ok=True)
    with (RESULTS/('.'+kind+'.lock')).open('a') as f:
        try:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError(f'已有 {kind} 任务正在运行。')
        yield

def stop_group(proc):
    if proc.poll() is not None:return
    os.killpg(proc.pid,signal.SIGINT)
    try:proc.wait(timeout=65)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
        try:proc.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()

class ProcessExitError(RuntimeError):
    def __init__(self, returncode, command):
        self.returncode = returncode
        super().__init__(f'命令退出码 {returncode}: {command}')


def monitored(cmd,run,env=None,**popen_options):
    """Log resource samples; stop the owned process group if disk reserve is lost."""
    import psutil
    proc=subprocess.Popen(list(map(str,cmd)),env=env,start_new_session=True,**popen_options)
    tracked={};resource_file=run/'resources.csv'
    new=not resource_file.exists()
    try:
        with resource_file.open('a') as f:
            if new:f.write('wall_monotonic_s,pid,name,cpu_percent,rss_bytes\n')
            while proc.poll() is None:
                if shutil.disk_usage(run).free<512*2**20:
                    raise RuntimeError('磁盘余量低于 512 MiB，已停止当前任务，保留已有结果。')
                try:children=[psutil.Process(proc.pid),*psutil.Process(proc.pid).children(recursive=True)]
                except psutil.Error:children=[]
                for child in children:
                    try:
                        if child.pid not in tracked:tracked[child.pid]=child;child.cpu_percent()
                        cpu=tracked[child.pid].cpu_percent();rss=child.memory_info().rss
                        f.write(f'{time.monotonic():.6f},{child.pid},{child.name()},{cpu:.3f},{rss}\n')
                    except psutil.Error:pass
                f.flush();time.sleep(.5)
        if proc.returncode:raise ProcessExitError(proc.returncode, cmd[0])
    finally:stop_group(proc)

def report(run):
    manifest_path = run / 'manifest.json'
    if manifest_path.is_file() and json.loads(manifest_path.read_text()).get('kind') == 'orb':
        from euroc.orb_slam3 import report as summarize_run
    else:
        from diagnostics_report import summarize_run
    path=summarize_run(run)
    print(f'报告：{path}',flush=True);return path

def euroc(args):
    check(args)
    if args.check:return
    with run_lock('euroc'):
        run,manifest=new_run(args.output,'euroc',args);status='complete';error=None
        env=os.environ.copy();env['ROS_DOMAIN_ID']=str(170+os.getpid()%40);env['ROS_LOCALHOST_ONLY']='1'
        env['ROS_LOG_DIR']=str(run/'ros');env['MPLCONFIGDIR']=str(run/'.matplotlib')
        if args.max_frames:env['CH13_MAX_FRAMES']=str(args.max_frames)
        if not args.keep_keyframe_cache:env['CH13_COMPACT_GRAPH']='1'
        if args.video:env['EUROC_RECORD_TRACKS']='1'
        manifest['ros_domain_id']=env['ROS_DOMAIN_ID'];manifest['replay_kind']='offline synchronous; not a real-time benchmark'
        manifest['keyframe_descriptors_saved']=args.keep_keyframe_cache
        (run/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
        try:
            for seq in names(args.sequence):
                for mode in (['imu','stereo'] if args.compare else ['imu']):
                    print(f'运行 {seq} / {mode}；进度日志在本次目录对应模式内。',flush=True)
                    monitored([sys.executable,PROJECT/'tools/euroc/run_offline.py',seq,mode,'--project',PROJECT,'--run-root',run],run,env)
                execute([sys.executable,PROJECT/'tools/euroc/analyze_euroc.py',seq,'--run-root',run,*(['--maps'] if args.dense else [])],env=env)
                if args.video:
                    monitored([sys.executable,PROJECT/'tools/euroc/render_replay.py',seq,run/seq/'imu',run/seq/'replay.mp4'],run,env)
            if args.tsdf:monitored([sys.executable,PROJECT/'tools/euroc/build_tsdf.py',args.sequence,'--run-root',run],run,env)
        except KeyboardInterrupt:status='interrupted';error='用户中断';raise
        except BaseException as exc:status='failed';error=exc;raise
        finally:
            try:report(run)
            except Exception as exc:
                print(f'诊断汇总失败：{exc}',file=sys.stderr)
                if status=='complete':status='failed';error=exc
            finish(run,manifest,status,error)
        print(f'完成。后续运行 ./run.sh open {run}',flush=True)

def simulation(args):
    if args.map and args.depth_mode == 'edge_consistency':
        raise ValueError('--depth-mode edge_consistency 需要在线建图，请移除 --map。')
    args.depth_mode = 'legacy' if args.map else resolve_depth_mode(PROJECT, args.depth_mode)
    free_space(args.output,args.min_free_gb)
    with run_lock('simulation'):
        run,manifest=new_run(args.output,'simulation',args);env=os.environ.copy()
        (run/'diagnostics').mkdir();env['CH13_RUN_DIR']=str(run);env['CH13_DIAGNOSTICS_DIR']=str(run/'diagnostics')
        cmd=[PROJECT/'start_sim.sh','--depth-mode',args.depth_mode]
        for key in ['build','check','mapping','dense','no_tools','no_rviz','myslam','software_rendering']:
            if getattr(args,key,False):cmd.append('--'+key.replace('_','-'))
        if args.map:cmd+=['--map',args.map]
        status='complete';error=None;recorder=None;recorder_log=None
        try:
            if not args.check:
                recorder_log=(run/'diagnostic_recorder.log').open('w')
                recorder=subprocess.Popen([sys.executable,str(PROJECT/'tools/record_mapping_diagnostics.py'),str(run/'diagnostics')],
                    env=env,start_new_session=True,stdout=recorder_log,stderr=subprocess.STDOUT)
            monitored(cmd,run,env)
        except KeyboardInterrupt:status='interrupted'
        except BaseException as exc:status='failed';error=exc;raise
        finally:
            if recorder is not None:stop_group(recorder)
            if recorder_log is not None:recorder_log.close()
            try:report(run)
            except Exception as exc:print(f'仿真报告未完成：{exc}',file=sys.stderr)
            finish(run,manifest,status,error)

def build(args):
    free_space(PROJECT,1)
    env=os.environ.copy();env['CMAKE_BUILD_PARALLEL_LEVEL']='2';env['MAKEFLAGS']='-j2'
    execute(['colcon','--log-base',PROJECT/'ros2_log','build','--base-paths',PROJECT,
             '--build-base',PROJECT/'ros2_build','--install-base',PROJECT/'ros2_install',
             '--packages-select','myslam','--executor','sequential','--cmake-args','-DCMAKE_BUILD_TYPE=Release'],cwd=PROJECT,env=env)

def resolve_run(value,kind='euroc'):
    p=(RESULTS/('latest-'+kind)) if value=='latest' else Path(value).expanduser()
    p=p.resolve()
    if not p.is_dir():raise RuntimeError(f'运行目录不存在：{p}')
    return p

def existing(args):
    run=resolve_run(args.run)
    if args.command=='report':report(run);return
    if args.command=='open':
        path=run/'report.html'
        if not path.exists():report(run)
        execute(['xdg-open',path]);return
    if args.command=='video':
        for seq in names(args.sequence):
            source=run/seq/'imu'
            if not (source/'feature_tracks.csv').is_file():raise RuntimeError(f'{source} 未记录特征坐标，请用 euroc --video 重跑所需序列。')
            free_space(run,1)
            monitored([sys.executable,PROJECT/'tools/euroc/render_replay.py',seq,source,run/seq/'replay.mp4'],run)
    if args.command=='tsdf':
        free_space(run,2)
        monitored([sys.executable,PROJECT/'tools/euroc/build_tsdf.py',args.sequence,'--run-root',run,
                   '--mode',args.mode],run)
    report(run)

def bytes_used(path):
    return sum(p.stat().st_size for p in Path(path).rglob('*') if p.is_file() and not p.is_symlink())

def storage(args):
    from storage_manager import storage_main
    storage_main(args,PROJECT)

def main():
    p=argparse.ArgumentParser(description='ch13 统一入口：回放、仿真、评测与存储管理。无需记住多个输出目录。')
    sub=p.add_subparsers(dest='command',required=True)
    e=sub.add_parser('euroc',help='跑 EuRoC；默认只生成轨迹和诊断，按需导出视频/地图')
    e.add_argument('sequence',nargs='?',choices=SEQUENCES+['all'],default='V1_02_medium')
    for flag in ['compare','video','dense','tsdf','check','keep-keyframe-cache']:e.add_argument('--'+flag,action='store_true')
    e.add_argument('--max-frames',type=int,default=0,help='0=完整序列；正数用于短回放检查')
    e.add_argument('--output',type=Path,default=RESULTS/'euroc',help='结果根目录，每次自动建立独立子目录')
    e.add_argument('--min-free-gb',type=float,default=2)
    e.set_defaults(func=euroc)
    orb=sub.add_parser('orb',help='运行官方 ORB-SLAM3 EuRoC 示例并导出评测')
    orb.add_argument('sequence',nargs='?',choices=SEQUENCES+['all'],default='V1_02_medium')
    orb.add_argument('--mode',choices=['imu','stereo','both'],default='imu')
    orb.add_argument('--viewer',action='store_true')
    orb.add_argument('--dense',action='store_true',help='使用导出的 ORB 位姿离线生成双目稠密点云')
    orb.add_argument('--check',action='store_true')
    orb.add_argument('--max-frames',type=int,default=0)
    orb.add_argument('--vins-run',type=Path)
    orb.add_argument('--output',type=Path,default=RESULTS/'orb')
    def run_orb(args):
        from euroc.orb_slam3 import run
        return run(args, PROJECT, sys.modules[__name__])
    orb.set_defaults(func=run_orb)
    orb_dense=sub.add_parser('orb-dense',help='为已有 ORB 回放生成稠密点云，无需重跑 SLAM')
    orb_dense.add_argument('run',nargs='?',default='latest')
    orb_dense.add_argument('--sequence',choices=SEQUENCES+['all'],default='all')
    orb_dense.add_argument('--mode',choices=['imu','stereo','both'],default='imu')
    def rebuild_orb_dense(args):
        from euroc.orb_slam3 import build_dense_map
        run = resolve_run(args.run, kind='orb')
        manifest = run / 'manifest.json'
        if not manifest.is_file() or json.loads(manifest.read_text()).get('kind') != 'orb':
            raise RuntimeError(f'请选择包含 ORB 回放结果的目录：{run}')
        modes = ('imu', 'stereo') if args.mode == 'both' else (args.mode,)
        outputs = [(name, mode, run / name / mode) for name in names(args.sequence) for mode in modes]
        available = [(name, mode, out) for name, mode, out in outputs
                     if (out / 'trajectory_body_final.tum').is_file()]
        if not available or (args.sequence != 'all' and len(available) != len(outputs)):
            raise RuntimeError(f'该目录缺少指定序列或模式的 ORB 位姿：{run}')
        with run_lock('orb'):
            free_space(run, 1)
            for name, mode, out in available:
                build_dense_map(PROJECT / name, name, mode, out)
            report(run)
    orb_dense.set_defaults(func=rebuild_orb_dense)
    orb_build=sub.add_parser('orb-build',help='独立编译 ORB-SLAM3 的两个 EuRoC 程序')
    orb_build.add_argument('--jobs',type=int,default=2)
    def build_orb(args):
        from euroc.orb_slam3 import build
        if args.jobs < 1:
            raise ValueError('--jobs 必须大于零')
        free_space(PROJECT,1)
        return build(PROJECT,args.jobs)
    orb_build.set_defaults(func=build_orb)
    s=sub.add_parser('sim',help='Gazebo + 双目惯性 SLAM + Nav2 + RViz')
    for flag in ['build','check','mapping','dense','no-tools','no-rviz','myslam','software-rendering']:s.add_argument('--'+flag,action='store_true')
    add_depth_mode_argument(s)
    s.add_argument('--map',type=Path);s.add_argument('--output',type=Path,default=RESULTS/'simulation');s.add_argument('--min-free-gb',type=float,default=2);s.set_defaults(func=simulation)
    b=sub.add_parser('build',help='编译安装 ROS 2 与离线回放程序');b.set_defaults(func=build)
    for command in ['report','open','video','tsdf']:
        c=sub.add_parser(command,help={'report':'重新汇总已有结果，不重新跑 SLAM','open':'打开报告','video':'对已有特征记录生成动画','tsdf':'对已有位姿进行 TSDF 融合'}[command])
        c.add_argument('run',nargs='?',default='latest')
        if command in ['video','tsdf']:c.add_argument('--sequence',choices=SEQUENCES+['all'],default='all')
        if command=='tsdf':c.add_argument('--mode',choices=['imu','stereo'],default='imu',help='ORB 回放的模式')
        c.set_defaults(func=existing)
    for command in ['teleop','status','diagnose']:
        c=sub.add_parser(command,help='连接正在运行的仿真');c.set_defaults(func=lambda a:execute([PROJECT/'start_sim.sh','--'+a.command]))
    m=sub.add_parser('save-map',help='在仿真仍运行时保存二维导航地图')
    m.add_argument('--output',type=Path,default=None)
    def save(a):
        prefix=a.output or PROJECT/'maps'/('stereo_lab_'+datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S'))
        prefix=prefix.expanduser().resolve();prefix.parent.mkdir(parents=True,exist_ok=True)
        if prefix.with_suffix('.yaml').exists():raise RuntimeError('地图已存在，换一个输出名字。')
        execute(['ros2','run','nav2_map_server','map_saver_cli','-f',prefix,'--ros-args','-p','use_sim_time:=true','-p','map_subscribe_transient_local:=true'])
        print(f'已保存 {prefix}.yaml 和图像文件')
    m.set_defaults(func=save)
    c=sub.add_parser('storage',help='查看占用；清理默认只预览，可显式 --apply')
    c.add_argument('--root',type=Path,default=RESULTS/'euroc');c.add_argument('--prune',action='store_true');c.add_argument('--keep-last',type=int,default=3);c.add_argument('--apply',action='store_true')
    c.add_argument('--restore-cache',type=Path);c.set_defaults(func=storage)
    if len(sys.argv)==1:p.print_help();return 0
    args=p.parse_args()
    if hasattr(args,'max_frames') and args.max_frames<0:p.error('--max-frames 不能小于 0')
    try:args.func(args)
    except KeyboardInterrupt:print('已停止；本次已记录的数据和诊断保留。',file=sys.stderr);return 130
    except Exception as exc:print(f'错误：{exc}',file=sys.stderr);return 1
    return 0

if __name__=='__main__':sys.exit(main())
