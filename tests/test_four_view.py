from __future__ import print_function
import os,subprocess,signal,time,json,math
import rospy
from gazebo_msgs.srv import GetModelState
from std_srvs.srv import Trigger
log=open('/tmp/upper-route-test.log','w');p=subprocess.Popen(['roslaunch','blade_inspection_sim','turbine.launch','gui:=false','rviz:=false'],stdout=log,stderr=subprocess.STDOUT,preexec_fn=os.setsid)
try:
 rospy.init_node('upper_route_test',anonymous=True,disable_signals=True);rospy.wait_for_service('/turbine/start',60)
 get=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)
 roots=[get('turbine_blade_%d'%i,'world').pose.position.z for i in [1,2,3]]
 assert roots[0]>15 and roots[1]<15 and roots[2]<15
 initial=get('inspection_drone','world').pose.position
 assert abs(initial.x-2)<.01 and abs(initial.y)<.01 and abs(initial.z-15)<.01
 print('INVERTED_Y_AND_FRONT_CENTER_OK');rospy.ServiceProxy('/turbine/start',Trigger)();rospy.sleep(.5)
 subprocess.check_call(['rosrun','blade_inspection_sim','segment_survey.py','--step','4','--dwell','1'])
 end=get('inspection_drone','world').pose.position
 assert abs(end.x+2)<.1 and abs(end.y)<.1 and abs(end.z-15)<.1
 directory=rospy.get_param('/inspection/last_saved_dir')
 with open(directory+'/metadata.json') as f:meta=json.load(f)
 with open(directory+'/flight_plan.json') as f:plan=json.load(f)
 assert meta['counts'][0]>100 and meta['counts'][1:]==[0,0]
 phases=[w['phase'] for w in plan['waypoints']]
 assert plan['scan_views_deg']==[0,90,180,270] and phases[-1]=='back_center'
 order=[]
 for phase,degrees,descending in [('front_up',0,False),('left_down',90,True),('back_up',180,False),('right_down',270,True)]:
  stations=[w for w in plan['waypoints'] if w['phase']==phase]
  assert len(stations)>=3
  heights=[w['z_m'] for w in stations]
  assert heights==sorted(heights,reverse=descending)
  for w in stations:
   azimuth=math.degrees(math.atan2(w['y_m'],w['x_m']))%360
   assert abs((azimuth-degrees+180)%360-180)<2
   assert abs(math.hypot(w['x_m'],w['y_m'])-2)<.1
   desired=math.radians(degrees)+math.pi
   assert abs((w['yaw_rad']-desired+math.pi)%(2*math.pi)-math.pi)<.1
  order.append(phases.index(phase))
 assert order==sorted(order)
 print('FOUR_VIEW_90_DEG_ROUNDTRIP_AND_AUTOSAVE_OK '+directory+' counts='+str(meta['counts']))
finally:
 p.send_signal(signal.SIGINT)
 for i in range(35):
  if p.poll() is not None:break
  time.sleep(1)
 if p.poll() is None:os.killpg(os.getpgid(p.pid),signal.SIGTERM)
