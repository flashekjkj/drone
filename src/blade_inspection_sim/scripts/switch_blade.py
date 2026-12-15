#!/usr/bin/env python
# -*- coding: utf-8 -*-
from __future__ import print_function
import argparse,os,sys
import rospy,rospkg
from gazebo_msgs.srv import GetWorldProperties,GetModelState,SpawnModel,DeleteModel
from geometry_msgs.msg import Pose

VARIANTS=['healthy','notch','dent','bulge','bend','twist']
def main():
    ap=argparse.ArgumentParser(description='Replace the live blade visual AND collision mesh; Gazebo remains running.')
    ap.add_argument('variant',choices=VARIANTS)
    ap.add_argument('--size',choices=['preview','full'])
    a=ap.parse_args(rospy.myargv()[1:]);rospy.init_node('switch_blade',anonymous=True)
    rospy.wait_for_service('/gazebo/spawn_sdf_model',timeout=45)
    size=a.size or rospy.get_param('/blade_inspection/size','preview')
    scale=.05 if size=='preview' else 1.
    root=rospkg.RosPack().get_path('blade_inspection_sim')
    mesh=os.path.join(root,'models/iea15mw_blade/meshes',a.variant+'.stl')
    if not os.path.isfile(mesh):raise RuntimeError('Missing mesh: '+mesh)
    world=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)()
    if not world.success:raise RuntimeError(world.status_message)
    allowed=['iea15mw_'+v for v in VARIANTS]+['iea15mw_live_'+v for v in VARIANTS]+['iea15mw_live_'+v+'_'+s for v in VARIANTS for s in ['preview','full']]+['iea15mw_blade']
    existing=[n for n in world.model_names if n in allowed]
    pose=Pose();pose.position.z=.5;pose.orientation.w=1
    if existing:
        state=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)(existing[0],'world')
        if not state.success:raise RuntimeError(state.status_message)
        pose=state.pose
    name='iea15mw_live_'+a.variant+'_'+size
    if name in existing:
        print('Already displaying '+a.variant);return
    geom='<geometry><mesh><uri>file://%s</uri><scale>%s %s %s</scale></mesh></geometry>'%(mesh,scale,scale,scale)
    xml='<sdf version="1.6"><model name="%s"><static>true</static><link name="blade"><collision name="collision">%s</collision><visual name="visual">%s<material><ambient>0.85 0.85 0.9 1</ambient><diffuse>0.9 0.9 0.95 1</diffuse></material></visual></link></model></sdf>'%(name,geom,geom)
    result=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)(name,xml,'',pose,'world')
    if not result.success:raise RuntimeError('Spawn failed; old blade retained: '+result.status_message)
    # Remove the old blade only after a successful insertion of the new one.
    for n in existing:
        result=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(n)
        if not result.success:
            rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(name)
            raise RuntimeError('Delete failed: '+result.status_message)
    rospy.set_param('/blade_inspection/variant',a.variant)
    rospy.set_param('/blade_inspection/size',size)
    print('SWITCH_OK variant=%s size=%s visual_and_collision=%s'%(a.variant,size,mesh))
    print('Discard frames acquired during replacement; this is a geometric example, not structural failure simulation.')
if __name__=='__main__':
    try:main()
    except (RuntimeError,rospy.ROSException,rospy.ServiceException) as e:print(str(e),file=sys.stderr);sys.exit(1)
