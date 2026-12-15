#!/usr/bin/env python
from __future__ import print_function
import argparse,math,time,json,os
import rospy,tf
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

def main():
    rospy.init_node('upper_blade_survey',anonymous=True)
    scale=float(rospy.get_param('/turbine/scale',.1));length=117.001*scale;hub=150*scale;root=hub+3*scale
    ap=argparse.ArgumentParser(description='Upper blade: front up, left down, back up, right down; azimuths 0/90/180/270 degrees; finish behind hub.')
    ap.add_argument('--distance',type=float,default=max(2,8*scale));ap.add_argument('--step',type=float,default=max(1.2,6*scale));ap.add_argument('--dwell',type=float,default=3)
    ap.add_argument('--no-save',action='store_true');a=ap.parse_args(rospy.myargv()[1:])
    if not(max(.5,5*scale)<=a.distance<=max(5,20*scale) and a.step>0 and a.dwell>=1):ap.error('Invalid distance, step or dwell')
    state={'pose':None,'moving':True,'rotating':False};trajectory=[]
    rospy.Subscriber('/drone/pose',PoseStamped,lambda m:state.update(pose=m.pose))
    rospy.Subscriber('/drone/moving',Bool,lambda m:state.update(moving=m.data))
    rospy.Subscriber('/turbine/rotating',Bool,lambda m:state.update(rotating=m.data))
    for service in ['/turbine/prepare_scan','/drone/emergency_stop','/blade_mapper/reset']:
        rospy.wait_for_service(service,timeout=60)
    def call(name):
        result=rospy.ServiceProxy(name,Trigger)()
        if not result.success:raise RuntimeError(result.message)
        return result
    pub=rospy.Publisher('/drone/goal',PoseStamped,queue_size=1,latch=True)
    def capture(enabled):rospy.set_param('/inspection/capture_enabled',bool(enabled))
    def reach(x,z,heading,phase,y=0):
        capture(False);rospy.set_param('/inspection/phase',phase)
        m=PoseStamped();m.header.frame_id='world';m.header.stamp=rospy.Time.now();m.pose.position.x=x;m.pose.position.y=y;m.pose.position.z=z
        q=tf.transformations.quaternion_from_euler(0,0,heading);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=q;pub.publish(m)
        deadline=time.time()+300
        while not rospy.is_shutdown():
            if state['rotating']:raise RuntimeError('Rotor moved during scan')
            p=state['pose']
            if p and not state['moving'] and math.sqrt((p.position.x-x)**2+(p.position.y-y)**2+(p.position.z-z)**2)<max(.04,.15*scale):break
            if time.time()>deadline:raise RuntimeError('Waypoint timeout: '+phase)
            rospy.sleep(.1)
        if rospy.is_shutdown():raise rospy.ROSInterruptException('Cancelled')
        actual=state['pose'];q=actual.orientation
        actual_yaw=tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]
        trajectory.append({'phase':phase,'x_m':actual.position.x,'y_m':actual.position.y,'z_m':actual.position.z,'yaw_rad':actual_yaw,'target_xyz_m':[x,y,z],'arrival_sim_s':rospy.Time.now().to_sec()})
    def orbit(degrees,z,phase):
        angle=math.radians(degrees)
        reach(a.distance*math.cos(angle),z,angle+math.pi,phase,y=a.distance*math.sin(angle))
    saved=None;complete=False
    try:
        capture(False);call('/drone/emergency_stop');call('/turbine/prepare_scan')
        rospy.set_param('/inspection/scanning',True);rospy.set_param('/inspection/target_blade',1)
        rospy.sleep(.5);call('/blade_mapper/reset')
        deadline=time.time()+10
        while state['pose'] is None and time.time()<deadline:rospy.sleep(.1)
        if state['pose'] is None:raise RuntimeError('No drone pose')
        top=min(280*scale,root+length+max(1,10*scale))
        # Reposition safely if a previous run left the scanner behind the rotor.
        if state['pose'].position.x<0 or abs(state['pose'].position.y)>.1:
            reach(state['pose'].position.x,top,0,'positioning',y=state['pose'].position.y)
            reach(a.distance,top,math.pi,'positioning')
        reach(a.distance,hub,math.pi,'front_center')
        spans=[];z=6*scale
        while z<length:spans.append(z);z+=a.step
        spans.append(length)
        views=[('front',spans,0,'front_up'),('left',list(reversed(spans)),90,'left_down'),('back',spans,180,'back_up'),('right',list(reversed(spans)),270,'right_down')]
        for index,(side,values,degrees,phase) in enumerate(views):
            if index:
                transfer_z=top if index%2 else root+spans[0]
                transfer_phase='tip_transfer' if index%2 else 'bottom_transfer'
                previous=views[index-1][2]
                if index%2:orbit(previous,transfer_z,transfer_phase)
                for azimuth in range(previous+30,degrees+1,30):orbit(azimuth,transfer_z,transfer_phase)
            for span in values:
                orbit(degrees,root+span,phase)
                rospy.sleep(.6);capture(True);rospy.sleep(a.dwell);capture(False)
                print('CAPTURE side=%s span=%.3fm'%(side,span));sys_stdout_flush()
        # The full-size nacelle extends rearward to x=-16m. Move farther
        # behind it before descending to hub height; compact default stays -2m.
        back_center=max(a.distance,20*scale)
        # The lowest scan station is above the simplified nacelle; return
        # around the rear arc at this height before descending behind it.
        for azimuth in [240,210,180]:orbit(azimuth,root+spans[0],'return_transfer')
        if back_center>a.distance:reach(-back_center,root+spans[0],0,'rear_clearance')
        reach(-back_center,hub,0,'back_center')
        if not a.no_save:
            saved=call('/blade_mapper/save').message
            with open(os.path.join(saved,'flight_plan.json'),'w') as f:json.dump({'target_blade':1,'rotor_pose':'inverted_Y_one_up_two_down','scan_views_deg':[0,90,180,270],'view_convention':'azimuth about world +Z from +X towards +Y; front=+X, left=+Y, back=-X, right=-Y','distance_m':a.distance,'step_m':a.step,'dwell_s':a.dwell,'scale':scale,'waypoints':trajectory},f,indent=2)
            rospy.set_param('/inspection/last_saved_dir',saved)
            print('SAVED '+saved)
        complete=True;print('SCAN_COMPLETE: behind hub, upper blade 1 only')
    finally:
        capture(False);rospy.set_param('/inspection/scanning',False);rospy.set_param('/inspection/phase','complete' if complete else 'aborted')
        try:call('/drone/emergency_stop')
        except Exception:pass

def sys_stdout_flush():
    import sys;sys.stdout.flush()
if __name__=='__main__':
    try:main()
    except rospy.ROSInterruptException:pass
