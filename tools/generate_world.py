#!/usr/bin/env python3
"""Rebuild committed world from URDF with Gazebo's URDF to SDF converter."""
from pathlib import Path
import subprocess
import argparse
import xml.etree.ElementTree as E
args=argparse.ArgumentParser();args.add_argument('--variant',choices=['fortress'],default='fortress');args.add_argument('--moveit',action='store_true',help='MoveIt variant: arm driven by ign_ros2_control instead of the Lab 2 position controllers');opts=args.parse_args();variant=opts.variant;MOVEIT=opts.moveit
ROOT=Path(__file__).resolve().parents[1]
urdf=ROOT/('src/arm_moveit_config/urdf/arm_ign.urdf' if MOVEIT else 'src/arm_description/urdf/arm.urdf')
result=subprocess.run(['ign' if variant=='fortress' else 'gz','sdf','-p',str(urdf)],check=True,capture_output=True,text=True)
model=E.fromstring(result.stdout).find('model')
if model is None: raise RuntimeError('gz sdf produced no model')
model.set('name','assignment_arm')
E.SubElement(model,'allow_auto_disable').text='false'
for lk in model.iter('link'):
 if lk.get('name','').startswith('finger'):
  for col in lk.iter('collision'):
   sf=E.SubElement(col,'surface');fr=E.SubElement(sf,'friction');o=E.SubElement(fr,'ode');E.SubElement(o,'mu').text='5.0';E.SubElement(o,'mu2').text='5.0'

# World constraint anchors base_link without adding a fake root link in the URDF.
j=E.SubElement(model,'joint',name='mount_to_world',type='fixed')
E.SubElement(j,'parent').text='world'; E.SubElement(j,'child').text='base_link'
for n in ([] if MOVEIT else range(1,5)):
 p=E.SubElement(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
 for k,v in [('joint_name',f'joint{n}'),('topic',f'/sim/joint{n}/cmd_pos'),('use_velocity_commands','true'),('cmd_max','1.5')]: E.SubElement(p,k).text=v
# Lab 3 gripper: force-PID mode so both fingers close reliably at any arm yaw and squeeze the cube symmetrically.
for jn in ('finger_left_joint','finger_right_joint'):
 p=E.SubElement(model,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
 for k,v in [('joint_name',jn),('topic','/sim/gripper/cmd_pos'),('use_velocity_commands','false'),('p_gain','200'),('i_gain','0'),('d_gain','5'),('cmd_max','20'),('cmd_min','-20')]: E.SubElement(p,k).text=v
p=E.SubElement(model,'plugin',filename='gz-sim-joint-state-publisher-system',name='gz::sim::systems::JointStatePublisher')
E.SubElement(p,'topic').text='/arm/joint_state'; E.SubElement(p,'update_rate').text='50'
for n in ['joint1','joint2','joint3','joint4','finger_left_joint','finger_right_joint']: E.SubElement(p,'joint_name').text=n
sdf=E.Element('sdf',version='1.9');w=E.SubElement(sdf,'world',name='arm_world')
E.SubElement(w,'gravity').text='0 0 -9.81'
physics=E.SubElement(w,'physics',name='default',type='ignored')
E.SubElement(physics,'max_step_size').text='0.001';E.SubElement(physics,'real_time_factor').text='1.0'
for file,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]: E.SubElement(w,'plugin',filename='gz-sim-'+file+'-system',name='gz::sim::systems::'+name)
light=E.SubElement(w,'light',name='sun',type='directional')
for k,v in [('pose','0 0 5 0 0 0'),('diffuse','0.9 0.9 0.9 1'),('specular','0.3 0.3 0.3 1'),('direction','-0.5 0.2 -1'),('cast_shadows','true')]:E.SubElement(light,k).text=v
# Local ground geometry. No internet Fuel models required.
ground=E.SubElement(w,'model',name='ground');E.SubElement(ground,'static').text='true'
l=E.SubElement(ground,'link',name='ground_link')
for tag in ['visual','collision']:
 item=E.SubElement(l,tag,name='plane_'+tag);g=E.SubElement(item,'geometry');p=E.SubElement(g,'plane');E.SubElement(p,'normal').text='0 0 1';E.SubElement(p,'size').text='2 2'
 if tag=='visual':
  mat=E.SubElement(item,'material');E.SubElement(mat,'ambient').text='0.65 0.68 0.7 1';E.SubElement(mat,'diffuse').text='0.65 0.68 0.7 1'
w.append(model)
# Lab 3 scene: a pedestal and a 30 mm cube at the demo pick pose, and a marker at the drop pose.
def box_model(name,pose,size,mass=None,rgba='0.9 0.2 0.2 1',cyl=False,visual_only=False):
 m=E.SubElement(w,'model',name=name)
 if mass is None: E.SubElement(m,'static').text='true'
 else: E.SubElement(m,'allow_auto_disable').text='false'
 E.SubElement(m,'pose').text=pose
 l=E.SubElement(m,'link',name='link')
 if mass:
  i=E.SubElement(l,'inertial');E.SubElement(i,'mass').text=str(mass)
  v=mass*size[0]**2/6;ine=E.SubElement(i,'inertia')
  for t in ('ixx','iyy','izz'):E.SubElement(ine,t).text=str(v)
  for t in ('ixy','ixz','iyz'):E.SubElement(ine,t).text='0'
 for tag in (['visual'] if visual_only else ['visual','collision']):
  it=E.SubElement(l,tag,name=tag);g=E.SubElement(it,'geometry')
  if cyl:
   c=E.SubElement(g,'cylinder');E.SubElement(c,'radius').text=str(size[0]);E.SubElement(c,'length').text=str(size[1])
  else:
   b=E.SubElement(g,'box');E.SubElement(b,'size').text=' '.join(map(str,size))
  if tag=='visual':
   mat=E.SubElement(it,'material');E.SubElement(mat,'ambient').text=rgba;E.SubElement(mat,'diffuse').text=rgba
  else:
   if mass:
    sf=E.SubElement(it,'surface');fr=E.SubElement(sf,'friction');o=E.SubElement(fr,'ode');E.SubElement(o,'mu').text='5.0';E.SubElement(o,'mu2').text='5.0'
 return m
# Lab 3 scene: a 30 mm cube resting on the ground at the pick pose (yaw-aligned with the radial arm plane), and a marker at the drop pose.
import math
CX, CY, CZ = 0.16, -0.08, 0.015
CYAW = math.atan2(CY, CX)
box_model('pick_object','%g %g %g 0 0 %g'%(CX,CY,CZ,CYAW),(0.03,0.03,0.03),mass=0.03,rgba='0.95 0.15 0.15 1')
box_model('drop_marker','0.2 0.1 0.001 0 0 0',(0.05,0.05,0.002),rgba='0.2 0.75 0.3 1',visual_only=True)
gui=E.SubElement(w,'gui',fullscreen='false')
p=E.SubElement(gui,'plugin',filename='MinimalScene',name='3D View')
for k,v in [('engine','ogre2'),('scene','scene'),('ambient_light','0.5 0.5 0.5'),('background_color','0.85 0.88 0.92'),('camera_pose','0.65 -0.7 0.55 0 0.35 2.35')]:E.SubElement(p,k).text=v
p=E.SubElement(gui,'plugin',filename='GzSceneManager',name='Scene Manager')
if variant=='fortress':
 for p in sdf.iter('plugin'):
  if p.get('filename','').startswith('gz-sim-'):
   p.set('filename',p.get('filename').replace('gz-sim-','ignition-gazebo-'))
  if p.get('name','').startswith('gz::sim::'):
   p.set('name',p.get('name').replace('gz::sim::','ignition::gazebo::'))
E.indent(sdf)
out=ROOT/'src/arm_simulation/worlds/arm_world.sdf';out=out.with_name('arm_world_fortress_moveit.sdf' if MOVEIT else 'arm_world_fortress.sdf') if variant=='fortress' else out;out.parent.mkdir(parents=True,exist_ok=True);out.write_text(E.tostring(sdf,encoding='unicode')+'\n')
print(out)
