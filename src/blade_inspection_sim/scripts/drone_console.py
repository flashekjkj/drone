#!/usr/bin/env python
from __future__ import print_function
import sys,select,termios,tty,argparse,time
import rospy,tf
from geometry_msgs.msg import Twist,PoseStamped
from std_srvs.srv import Trigger

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--goto',nargs=3,type=float);ap.add_argument('--yaw',type=float,default=180);a=ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('drone_console',anonymous=True)
    if a.goto:
        p=rospy.Publisher('/drone/goal',PoseStamped,queue_size=1,latch=True);rospy.sleep(.5)
        m=PoseStamped();m.header.frame_id='world';m.header.stamp=rospy.Time.now();m.pose.position.x,m.pose.position.y,m.pose.position.z=a.goto
        q=tf.transformations.quaternion_from_euler(0,0,a.yaw*3.14159265359/180);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=q
        p.publish(m);rospy.sleep(.5);return
    if not sys.stdin.isatty():raise RuntimeError('Run keyboard console in an interactive WSL terminal')
    pub=rospy.Publisher('/drone/cmd_vel',Twist,queue_size=1)
    print('W/S forward/back, A/D left/right, R/F up/down, J/L yaw, I/K pitch; SPACE stop, X exit. Hold keys; command timeout=0.35s. Max 2m/s.')
    settings=termios.tcgetattr(sys.stdin)
    try:
        tty.setraw(sys.stdin.fileno())
        while not rospy.is_shutdown():
            if not select.select([sys.stdin],[],[],.1)[0]:continue
            key=sys.stdin.read(1).lower();m=Twist()
            if key in ['x','\x03',' ']:
                rospy.ServiceProxy('/drone/emergency_stop',Trigger)()
                if key!=' ':break
            if key=='w':m.linear.x=1
            elif key=='s':m.linear.x=-1
            elif key=='a':m.linear.y=1
            elif key=='d':m.linear.y=-1
            elif key=='r':m.linear.z=1
            elif key=='f':m.linear.z=-1
            elif key=='j':m.angular.z=.15
            elif key=='l':m.angular.z=-.15
            elif key=='i':m.angular.y=.1
            elif key=='k':m.angular.y=-.1
            pub.publish(m)
    finally:pub.publish(Twist());termios.tcsetattr(sys.stdin,termios.TCSADRAIN,settings)
if __name__=='__main__':main()
