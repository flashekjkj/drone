#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Inspect N live frames; optionally save finite, nonzero XYZ as PCD.
No pose registration: keep scanner/target stationary during accumulation.
"""
from __future__ import print_function
import argparse, os, sys, time, math, json, threading
import rospy
from sensor_msgs.msg import PointCloud

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--topic',default='/scan'); p.add_argument('--frames',type=int,default=10)
    p.add_argument('--timeout',type=float,default=30); p.add_argument('--output')
    a=p.parse_args(rospy.myargv()[1:])
    if a.frames<1 or a.timeout<=0:p.error('frames and timeout must be positive')
    output=os.path.abspath(os.path.expanduser(a.output)) if a.output else None
    if output and os.path.exists(output):p.error('Output already exists; choose a new filename')
    rospy.init_node('blade_cloud_tools',anonymous=True)
    messages=[]; lock=threading.Lock(); done=threading.Event()
    def receive(m):
        with lock:
            if len(messages)<a.frames:messages.append(m)
            if len(messages)>=a.frames:done.set()
    sub=rospy.Subscriber(a.topic,PointCloud,receive,queue_size=30)
    completed=done.wait(a.timeout);sub.unregister()
    if not completed:raise RuntimeError('Timeout: received %d/%d frames; check ROS_MASTER_URI and /scan'%(len(messages),a.frames))
    points=[]; rejected=0; frame=messages[0].header.frame_id
    for m in messages:
        if m.header.frame_id!=frame:raise RuntimeError('Coordinate frame changed; refusing unregistered merge')
        for q in m.points:
            v=(q.x,q.y,q.z)
            if not any(v) or any(math.isnan(t) or math.isinf(t) for t in v):rejected+=1
            else:points.append(v)
    summary={'frames':len(messages),'frame_id':frame,'valid_points':len(points),'rejected_zero_or_nonfinite':rejected,'registered':False}
    if not points:raise RuntimeError('No valid returns; check target position')
    if output:
        directory=os.path.dirname(output)
        if not os.path.isdir(directory):os.makedirs(directory)
        import io
        with io.open(os.open(output,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o644),'w',encoding='ascii') as f:
            f.write(u'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n'%(len(points),len(points)))
            for q in points:f.write(u'%.6f %.6f %.6f\n'%q)
        summary['output']=output
    print(json.dumps(summary,indent=2))
if __name__=='__main__':
    try:main()
    except (RuntimeError,rospy.ROSException) as e:print(str(e),file=sys.stderr);sys.exit(1)
