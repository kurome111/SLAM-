#!/usr/bin/env python3
"""Read existing mapper diagnostic topics into CSV; publish nothing."""
import argparse
import csv
from pathlib import Path
import re

DEPTH=['stamp_s','raw','accepted','consistency_rejected','uncertainty_rejected','ground','obstacles','odom_tf','plane_fitted','max_depth_m','sensitivity_limit_m']
MAPPING=['stamp_s','rebuilt','reason','stored','new_scans','corrected_scans','missing_poses','waiting_for_pose','dropped_pending',
         'resident_scans','archived_scans','archive_bytes','incremental','projected_scans','replayed_scans','replayed_votes',
         'changed_cells','removed_occupied_cells','occupied_cells','elapsed_ms','update_ms','rebuild_ms','path_age_wall_s']

def fields(text):return dict(re.findall(r'([A-Za-z_]+)=([^\s,]+)',text))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args()
    a.directory.mkdir(parents=True,exist_ok=True)
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String
    rclpy.init();node=rclpy.create_node('ch13_diagnostic_recorder',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
    files=[];subscriptions=[]
    try:
        qos=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        for name,columns,topic in [('depth',DEPTH,'/stereo/depth/diagnostics'),('mapping',MAPPING,'/mapping/diagnostics')]:
            # Lazily create a file only when a measurement actually arrives.
            state={}
            def callback(message,name=name,columns=columns,state=state):
                if 'file' not in state:
                    stream=(a.directory/(name+'.csv')).open('w');files.append(stream)
                    state['file']=stream;state['writer']=csv.DictWriter(stream,fieldnames=columns,extrasaction='ignore');state['writer'].writeheader()
                values=fields(message.data)
                if name=='mapping':values['stamp_s']=f'{node.get_clock().now().nanoseconds*1e-9:.9f}'
                state['writer'].writerow(values);state['file'].flush()
            subscriptions.append(node.create_subscription(String,topic,callback,qos))
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        for stream in files:stream.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
