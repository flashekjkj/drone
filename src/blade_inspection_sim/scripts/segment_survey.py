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
    ap=argparse.ArgumentParser(description='Upper blade: front up, left-rear down, right-rear up; azimuths 0/120/240 degrees; finish behind hub.')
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
        if state['pose'].position.x<0:
            reach(state['pose'].position.x,top,0,'positioning');reach(a.distance,top,math.pi,'positioning')
        reach(a.distance,hub,math.pi,'front_center')
        spans=[];z=6*scale
        while z<length:spans.append(z);z+=a.step
        spans.append(length)
        for side,values,degrees,phase in [('front',spans,0,'front_up'),('left_rear',list(reversed(spans)),120,'left_rear_down'),('right_rear',spans,240,'right_rear_up')]:
            if side=='left_rear':
                orbit(0,top,'tip_transfer')
                for azimuth in [30,60,90,120]:orbit(azimuth,top,'tip_transfer')
            elif side=='right_rear':
                # At the bottom, follow a rear arc rather than cutting across
                # the blade/rotor axis. All waypoints remain behind the rotor.
                for azimuth in [150,180,210,240]:orbit(azimuth,root+spans[0],'bottom_transfer')
            for span in values:
                orbit(degrees,root+span,phase)
                rospy.sleep(.6);capture(True);rospy.sleep(a.dwell);capture(False)
                print('CAPTURE side=%s span=%.3fm'%(side,span));sys_stdout_flush()
        # The full-size nacelle extends rearward to x=-16m. Move farther
        # behind it before descending to hub height; compact default stays -2m.
        back_center=max(a.distance,20*scale)
        orbit(240,top,'return_transfer')
        for azimuth in [210,180]:orbit(azimuth,top,'return_transfer')
        if back_center>a.distance:reach(-back_center,top,0,'rear_clearance')
        reach(-back_center,hub,0,'back_center')
        if not a.no_save:
            saved=call('/blade_mapper/save').message
            with open(os.path.join(saved,'flight_plan.json'),'w') as f:json.dump({'target_blade':1,'rotor_pose':'inverted_Y_one_up_two_down','scan_views_deg':[0,120,240],'view_convention':'azimuth about world +Z from +X towards +Y; left-rear=+Y','distance_m':a.distance,'step_m':a.step,'dwell_s':a.dwell,'scale':scale,'waypoints':trajectory},f,indent=2)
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
