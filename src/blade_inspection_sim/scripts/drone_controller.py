#!/usr/bin/env python
import math,threading
import numpy as np
import rospy,tf
from gazebo_msgs.srv import SetModelState,GetModelState
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Twist,PoseStamped
from std_msgs.msg import Bool
from std_srvs.srv import Trigger,TriggerResponse

def main():
    rospy.init_node('drone_controller');scale=float(rospy.get_param('/turbine/scale',.1));speed=max(.2,2*math.sqrt(scale));settle=max(.01,.08*math.sqrt(scale));rospy.wait_for_service('/gazebo/get_model_state',60)
    get=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState);setpose=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)
    state=None
    while not rospy.is_shutdown():
        state=get('inspection_drone','world')
        if state.success:break
        rospy.sleep(.2)
    pos=np.array([state.pose.position.x,state.pose.position.y,state.pose.position.z]);yaw=math.pi;pitch=0.;vel=np.zeros(3)
    shared={'cmd':Twist(),'last':rospy.Time(0),'goal':None,'rotating':True};lock=threading.Lock()
    def command(m):
        with lock:shared.update(cmd=m,last=rospy.Time.now(),goal=None)
    def goal(m):
        if m.header.frame_id!='world':rospy.logwarn('Goal must be in world frame');return
        with lock:shared['goal']=m.pose
    def rotating(m):
        with lock:shared['rotating']=m.data
    rospy.Subscriber('/drone/cmd_vel',Twist,command);rospy.Subscriber('/drone/goal',PoseStamped,goal)
    rospy.Subscriber('/turbine/rotating',Bool,rotating)
    def emergency(req):
        with lock:shared.update(cmd=Twist(),last=rospy.Time(0),goal=None)
        vel[:]=0
        return TriggerResponse(True,'Drone halted')
    rospy.Service('/drone/emergency_stop',Trigger,emergency)
    pub=rospy.Publisher('/drone/pose',PoseStamped,queue_size=5);motion=rospy.Publisher('/drone/moving',Bool,queue_size=1,latch=True)
    rate=rospy.Rate(30);last=rospy.Time.now()
    while not rospy.is_shutdown():
        now=rospy.Time.now();dt=max(0,min((now-last).to_sec(),.1));last=now
        with lock:c=shared['cmd'];g=shared['goal'];recent=(now-shared['last']).to_sec()<.35;rotor_rotating=shared['rotating']
        desired=np.zeros(3);turning=False
        if g is not None:
            target=np.array([g.position.x,g.position.y,g.position.z]);delta=target-pos;dist=np.linalg.norm(delta)
            if dist>settle:desired=delta/max(dist,1e-9)*min(speed,dist)
            q=g.orientation;_,pgoal,ygoal=tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])
            turning=abs(pgoal-pitch)>.01 or abs(math.atan2(math.sin(ygoal-yaw),math.cos(ygoal-yaw)))>.01
            pitch+=max(-.1*dt,min(.1*dt,pgoal-pitch))
            yaw+=max(-.15*dt,min(.15*dt,math.atan2(math.sin(ygoal-yaw),math.cos(ygoal-yaw))))
        elif recent:
            desired=np.array([math.cos(yaw)*c.linear.x-math.sin(yaw)*c.linear.y,math.sin(yaw)*c.linear.x+math.cos(yaw)*c.linear.y,c.linear.z])
            n=np.linalg.norm(desired)
            if n>speed:desired*=speed/n
            yaw+=max(-.2,min(.2,c.angular.z))*dt;pitch=max(-.6,min(.6,pitch+c.angular.y*dt))
        vel+=np.clip(desired-vel,-.8*math.sqrt(scale)*dt,.8*math.sqrt(scale)*dt);previous=pos.copy();pos+=vel*dt
        clamped=np.clip(pos,[-max(10,100*scale),-150*scale,max(.5,5*scale)],[max(10,100*scale),150*scale,280*scale]);vel[clamped!=pos]=0;pos=clamped
        # Permit side views of the stationary upper blade above the nacelle,
        # while retaining a central exclusion slab elsewhere in the rotor disk.
        # This is a simplified geometric corridor, not a collision checker.
        side_corridor=not rotor_rotating and pos[2]>=(150+6)*scale and abs(pos[1])>=4*scale
        if math.hypot(pos[1],pos[2]-150*scale)<123*scale and abs(pos[0])<5*scale and not side_corridor:
            pos[0]=5*scale if previous[0]>=0 else -5*scale;vel[0]=0
        s=ModelState();s.model_name='inspection_drone';s.reference_frame='world';s.pose.position.x,s.pose.position.y,s.pose.position.z=pos
        q=tf.transformations.quaternion_from_euler(0,pitch,yaw);s.pose.orientation.x,s.pose.orientation.y,s.pose.orientation.z,s.pose.orientation.w=q
        r=setpose(s)
        if not r.success:rospy.logerr_throttle(5,r.status_message)
        msg=PoseStamped();msg.header.stamp=now;msg.header.frame_id='world';msg.pose=s.pose;pub.publish(msg)
        motion.publish(turning or np.linalg.norm(vel)>max(.005,.03*math.sqrt(scale)) or (g is not None and np.linalg.norm(target-pos)>max(.02,.1*math.sqrt(scale))) or (recent and (abs(c.angular.z)+abs(c.angular.y)>.01)))
        rate.sleep()
if __name__=='__main__':
    try:main()
    except rospy.ROSInterruptException:pass
