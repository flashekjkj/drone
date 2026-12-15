#!/usr/bin/env python
from __future__ import print_function
import math,os,threading
import rospy,rospkg,tf
from gazebo_msgs.srv import SpawnModel,SetModelState,GetWorldProperties
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose
from std_srvs.srv import Trigger,TriggerResponse
from std_msgs.msg import Float64,Bool

def blade_pose(i,angle):
    scale=float(rospy.get_param('/turbine/scale',.1))
    theta=angle+2*math.pi*(i-1)/3
    p=Pose();p.position.y=-3*scale*math.sin(theta);p.position.z=(150+3*math.cos(theta))*scale
    q=tf.transformations.quaternion_from_euler(theta,0,0)
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=q
    return p

def main():
    rospy.init_node('turbine_controller');rospy.wait_for_service('/gazebo/spawn_sdf_model',60)
    root=rospkg.RosPack().get_path('blade_inspection_sim')
    spawn=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)
    setter=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)
    angle=[0.0];active=[False];lock=threading.RLock()
    for i in range(1,4):
        variant=rospy.get_param('~blade%d'%i,'healthy')
        if variant not in ['healthy','notch','dent','bulge','bend','twist']:raise ValueError(variant)
        f=('source/original.stl' if variant=='healthy' else 'meshes/'+variant+'.stl')
        if rospy.get_param('~lightweight',True):f='meshes_lite/'+variant+'.stl'
        mesh=os.path.join(root,'models/iea15mw_blade',f)
        scale=float(rospy.get_param('/turbine/scale',.1))
        geo='<geometry><mesh><uri>file://%s</uri><scale>%s %s %s</scale></mesh></geometry>'%(mesh,scale,scale,scale)
        xml='<sdf version="1.6"><model name="blade"><static>true</static><link name="blade"><visual name="v">%s<material><ambient>0.8 0.85 0.9 1</ambient><diffuse>0.85 0.9 0.95 1</diffuse></material></visual><collision name="c">%s</collision></link></model></sdf>'%(geo,geo)
        r=spawn('turbine_blade_%d'%i,xml,'',blade_pose(i,angle[0]),'world')
        if not r.success:raise RuntimeError(r.status_message)
    def start(req):
        if rospy.get_param('/inspection/scanning',False):return TriggerResponse(False,'Survey active; cancel it before starting rotor')
        active[0]=True;return TriggerResponse(True,'Rotor started; mapping capture inhibited')
    def stop(req):active[0]=False;return TriggerResponse(True,'Rotor stopped at current angle')
    def prepare(req):
        with lock:
            active[0]=False;angle[0]=0.0
            for i in range(1,4):
                m=ModelState();m.model_name='turbine_blade_%d'%i;m.reference_frame='world';m.pose=blade_pose(i,0.0)
                result=setter(m)
                if not result.success:return TriggerResponse(False,result.status_message)
            return TriggerResponse(True,'Rotor stopped/reset: blade 1 up, blades 2/3 down')
    rospy.Service('/turbine/prepare_scan',Trigger,prepare)
    rospy.Service('/turbine/start',Trigger,start);rospy.Service('/turbine/stop',Trigger,stop)
    pub=rospy.Publisher('/turbine/angle',Float64,queue_size=1,latch=True)
    moving=rospy.Publisher('/turbine/rotating',Bool,queue_size=1,latch=True)
    last=rospy.Time.now();rate=rospy.Rate(20)
    while not rospy.is_shutdown():
        now=rospy.Time.now();dt=max(0,min((now-last).to_sec(),.2));last=now
        with lock:
            if active[0]:
                rpm=max(0,min(float(rospy.get_param('/turbine/rpm',1)),7.56))
                angle[0]=(angle[0]+rpm*2*math.pi/60*dt)%(2*math.pi)
                for i in range(1,4):
                    s=ModelState();s.model_name='turbine_blade_%d'%i;s.pose=blade_pose(i,angle[0]);s.reference_frame='world'
                    r=setter(s)
                    if not r.success:rospy.logerr_throttle(5,r.status_message)
        pub.publish(angle[0]);moving.publish(active[0]);rate.sleep()
if __name__=='__main__':
    try:main()
    except rospy.ROSInterruptException:pass
