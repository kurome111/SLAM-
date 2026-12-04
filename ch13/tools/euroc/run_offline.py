#!/usr/bin/env python3
"""Run one isolated EuRoC mode; clean up both processes on any exit path."""
import argparse
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

def prepare_config(project, output, use_imu):
    template=project.parent/'3rdparty/VINS-Fusion/config/euroc'
    graph=output/'pose_graph';graph.mkdir()
    for name in ['cam0_mei.yaml','cam1_mei.yaml']:shutil.copyfile(template/name,output/name)
    text=(template/'euroc_stereo_imu_config.yaml').read_text()
    overrides={'imu':int(use_imu),'output_path':f'"{output}"','pose_graph_save_path':f'"{graph}/"','show_track':0,'save_image':0}
    for key,value in overrides.items():
        text,n=re.subn(rf'(?m)^{key}:.*$',lambda _:f'{key}: {value}',text)
        if n!=1:raise RuntimeError(f'Expected one config key {key}')
    config=output/'stereo.yaml';config.write_text(text);return config

def stop(process):
    if process is None or process.poll() is not None:return
    process.send_signal(signal.SIGINT)
    try:process.wait(timeout=40)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:process.kill();process.wait()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('sequence');p.add_argument('mode',choices=['imu','stereo'])
    p.add_argument('--project',type=Path,required=True);p.add_argument('--run-root',type=Path,required=True)
    a=p.parse_args();out=a.run_root/a.sequence/a.mode;out.mkdir(parents=True,exist_ok=True)
    if (out/'vio.csv').exists():raise RuntimeError(f'Refusing to overwrite existing mode: {out}')
    config=prepare_config(a.project,out,a.mode=='imu')
    import os
    (out/'diagnostics').mkdir(exist_ok=True)
    os.environ['CH13_DIAGNOSTICS_DIR']=str(out/'diagnostics')
    apps=a.project/'ros2_install/myslam/lib/myslam'
    loop=fed=None
    try:
        with (out/'vins_loop_fusion_node.log').open('w') as lf,(out/'vins_fusion_node.log').open('w') as ef:
            loop=subprocess.Popen([str(apps/'vins_loop_fusion_node'),str(config)],stdout=lf,stderr=subprocess.STDOUT)
            fed=subprocess.Popen([str(apps/'euroc_vins_replay'),str(config),str(a.project/a.sequence/'mav0'),str(out)],stdout=ef,stderr=subprocess.STDOUT)
            with (out/'vins_fusion_node.log').open() as progress:
                while fed.poll() is None:
                    if loop.poll() is not None:raise RuntimeError('Loop process exited during input')
                    for line in progress:
                        if line.startswith('pairs '):print(f'{a.sequence}/{a.mode}: {line.strip()}',flush=True)
                    time.sleep(.2)
            if fed.returncode:raise RuntimeError(f'Replay exited {fed.returncode}; inspect {out}/vins_fusion_node.log')
            # Upstream graph optimization wakes every two seconds.
            time.sleep(8)
            stop(loop)
            if loop.returncode:raise RuntimeError(f'Loop process exited {loop.returncode}')
    finally:stop(fed);stop(loop)
    graph=out/'pose_graph/pose_graph.txt'
    if not graph.is_file() or not graph.stat().st_size:
        if not int(os.environ.get('CH13_MAX_FRAMES','0')):raise RuntimeError('No pose graph was exported')
        print('短片段尚无回环图；后续仅按原始 VIO 评测，不声明回环修正。',flush=True)
    print(f'{a.sequence} {a.mode}: completed -> {out}',flush=True)

if __name__=='__main__':main()
