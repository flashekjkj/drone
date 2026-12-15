#!/usr/bin/env python
from __future__ import print_function
import os,json,math,threading,datetime
import numpy as np
import rospy,tf
from sensor_msgs.msg import PointCloud
from geometry_msgs.msg import Point32
from std_msgs.msg import Bool,Float64
from std_srvs.srv import Trigger,TriggerResponse

def main():
    rospy.init_node('blade_mapper');scale=float(rospy.get_param('/turbine/scale',.1));lock=threading.RLock();listener=tf.TransformListener()
    state={'moving':True,'rotating':False,'angle':0.0,'frames':0,'dropped_tf':0,'settled':rospy.Time.now()};maps=[{}, {}, {}]
    voxel=float(rospy.get_param('~voxel',.05));out=os.path.expanduser(rospy.get_param('~output_dir','~/livox_ws/data'))
    def moving(m):
        if m.data:state['settled']=rospy.Time.now()
        state['moving']=m.data
    rospy.Subscriber('/drone/moving',Bool,moving)
    rospy.Subscriber('/turbine/rotating',Bool,lambda m:state.update(rotating=m.data))
    rospy.Subscriber('/turbine/angle',Float64,lambda m:state.update(angle=m.data))
    def transform(i):
        a=state['angle']+i*2*math.pi/3;c=math.cos(a);s=math.sin(a)
        R=np.array([[1,0,0],[0,c,-s],[0,s,c]]);t=np.array([0,-3*s*scale,(150+3*c)*scale]);return R,t
    def scan(m):
        if not rospy.get_param('/inspection/capture_enabled',False) or state['rotating'] or state['moving'] or (rospy.Time.now()-state['settled']).to_sec()<.5:return
        try:
            listener.waitForTransform('world',m.header.frame_id,m.header.stamp,rospy.Duration(.2))
            t,q=listener.lookupTransform('world',m.header.frame_id,m.header.stamp)
        except (tf.Exception,tf.LookupException,tf.ConnectivityException,tf.ExtrapolationException):state['dropped_tf']+=1;return
        pts=np.array([(p.x,p.y,p.z) for p in m.points if any((p.x,p.y,p.z))],dtype=float)
        if not len(pts):return
        rr=np.linalg.norm(pts,axis=1);pts=pts[np.isfinite(pts).all(axis=1)&(rr>=.2)&(rr<=max(5,20*scale))]
        R=tf.transformations.quaternion_matrix(q)[:3,:3];world=pts.dot(R.T)+np.array(t)
        with lock:
            for i in range(3):
                if i+1!=int(rospy.get_param('/inspection/target_blade',1)):continue
                B,b=transform(i);local=(world-b).dot(B)
                mask=(local[:,2]>=4*scale)&(local[:,2]<=117.1*scale)&(np.abs(local[:,0])<15*scale)&(np.abs(local[:,1])<12*scale)
                for v in local[mask]:
                    k=tuple(np.floor(v/voxel).astype(int));old=maps[i].get(k)
                    if old is None:
                        if len(maps[i])<100000:maps[i][k]=[v.copy(),1]
                    else:old[0]+=v;old[1]+=1
            state['frames']+=1
    rospy.Subscriber('/scan',PointCloud,scan,queue_size=5)
    pub=rospy.Publisher('/inspection/map',PointCloud,queue_size=1,latch=True)
    def publish(event):
        m=PointCloud();m.header.stamp=rospy.Time.now();m.header.frame_id='world'
        with lock:
            for i in range(3):
                B,b=transform(i)
                for sums,n in maps[i].values():
                    v=B.dot(sums/n)+b;m.points.append(Point32(*[float(x) for x in v]))
        pub.publish(m)
    rospy.Timer(rospy.Duration(1),publish)
    def save(req):
        if not any(len(m) for m in maps):return TriggerResponse(False,'No mapped points; stop rotor and scanner and verify /scan and TF')
        directory=os.path.join(out,'survey_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));os.makedirs(directory)
        meta={'method':'Gazebo ground-truth pose fusion, stationary frames only, NOT SLAM','voxel_m':voxel,'frame':'individual blade root coordinates; local +Z span','rotor_angle_rad':state['angle'],'scale':scale,'hub_height_m':150*scale,'root_radius_m':3*scale,'length_m':117.001*scale,'target_blade':int(rospy.get_param('/inspection/target_blade',1)),'variants':[rospy.get_param('/turbine_controller/blade%d'%i,'healthy') for i in range(1,4)],'lightweight_mesh':rospy.get_param('/turbine_controller/lightweight',True),'phase':rospy.get_param('/inspection/phase','unknown'),'counts':[],'frames':state['frames'],'dropped_tf':state['dropped_tf'],'coverage':'partial observed surfaces only; no automatic hole filling'}
        with lock:
            for i in range(3):
                points=[s/n for s,n in maps[i].values()];meta['counts'].append(len(points))
                with open(os.path.join(directory,'blade_%d.pcd'%(i+1)),'w') as f:
                    f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA ascii\n'%(len(points),len(points)))
                    for v in points:f.write('%.6f %.6f %.6f\n'%tuple(v))
        with open(os.path.join(directory,'metadata.json'),'w') as f:json.dump(meta,f,indent=2)
        return TriggerResponse(True,directory)
    def reset(req):
        with lock:
            for m in maps:m.clear()
            state['frames']=0
        return TriggerResponse(True,'Map cleared')
    rospy.Service('~status',Trigger,lambda req:TriggerResponse(True,json.dumps({'points':[len(m) for m in maps],'accepted_frames':state['frames'],'dropped_tf':state['dropped_tf'],'scanner_moving':bool(state['moving']),'rotor_rotating':bool(state['rotating'])})));rospy.Service('~save',Trigger,save);rospy.Service('~reset',Trigger,reset);rospy.spin()
if __name__=='__main__':
    try:main()
    except rospy.ROSInterruptException:pass
