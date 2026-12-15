import sys,json,argparse
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent/'mesh_tools'))
import numpy as np
import trimesh

ap=argparse.ArgumentParser();ap.add_argument('--input',default='iea_original.stl');ap.add_argument('--output',default=str(Path(__file__).parent/'defect_assets'));args=ap.parse_args()
out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
m=trimesh.load_mesh(args.input,process=True)
if not m.is_watertight:
    trimesh.repair.fill_holes(m)
assert m.is_watertight and m.is_volume, 'Healthy reference must be a closed, oriented solid'
# Original STL has triangles spanning almost the whole blade. Subdivide before
# nonlinear deformation, otherwise only sparse vertices move and the shape kinks.
vv,ff=trimesh.remesh.subdivide_to_size(m.vertices,m.faces,max_edge=3.,max_iter=8)
m=trimesh.Trimesh(vv,ff,process=True)
v=m.vertices.copy();L=v[:,2].max();r=v[:,2]/L
report={'length_m':float(L),'preview_scale':.05,'original_watertight':bool(m.is_watertight),'variants':{}}
def save(name,mesh,params):
    assert mesh.is_watertight and mesh.is_volume,name+' invalid volume'
    mesh.export(str(out/(name+'.stl')))
    report['variants'][name]={'triangles':len(mesh.faces),'watertight':bool(mesh.is_watertight),'volume_m3':float(mesh.volume),'parameters':params}
save('healthy',m,{})
b=m.copy();b.vertices[:,0]+=12*r**2
save('bend',b,{'tip_displacement_m':12,'preview_tip_displacement_m':.6,'formula':'dx=12*(z/L)^2; prescribed geometry, not FEM'})
# Rotate around a sectional centerline rather than around the global origin.
stations=np.linspace(0,L,100);centers=[]
for z in stations:
    pts=v[np.abs(v[:,2]-z)<L/80,:2]
    if not len(pts):pts=v[[np.argmin(np.abs(v[:,2]-z))],:2]
    centers.append((pts.min(0)+pts.max(0))/2)
c=np.array(centers); cx=np.interp(v[:,2],stations,c[:,0]);cy=np.interp(v[:,2],stations,c[:,1])
t=np.deg2rad(35)*r**2;x=v[:,0]-cx;y=v[:,1]-cy
b=m.copy();b.vertices[:,0]=cx+x*np.cos(t)-y*np.sin(t);b.vertices[:,1]=cy+x*np.sin(t)+y*np.cos(t)
save('twist',b,{'tip_additional_twist_deg':35,'axis':'sectional bounding-box centerline; z-dependent twist'})
# A smooth local patch on the +X-facing surface, near z=35 m.
z0=60.;pts=v[np.abs(v[:,2]-z0)<2];y0=float((pts[:,1].min()+pts[:,1].max())/2)
q=((v[:,2]-z0)/8.)**2+((v[:,1]-y0)/1.5)**2
w=np.where(q<1,(1-np.minimum(q,1))**2,0.)
front=np.clip(m.vertex_normals[:,0],0,1)
w=w*front;w=w/(w.max() or 1)
for name,depth in [('dent',-.35),('bulge',1.2)]:
    b=m.copy();d=depth*w;b.vertices[:,0]+=d
    save(name,b,{'center_z_m':z0,'center_y_m':y0,'radius_z_m':8,'radius_y_m':1.5,'requested_displacement_m':depth,'actual_max_displacement_m':float(np.max(np.abs(d))),'preview_max_displacement_m':float(np.max(np.abs(d))*.05),'direction':'smooth +X surface displacement'})
z0=60.;pts=v[np.abs(v[:,2]-z0)<4];edge=float(pts[:,1].max());cut=trimesh.creation.box(extents=[30,4,8]);cut.apply_translation([0,edge+2-.8,z0])
b=trimesh.boolean.difference([m,cut],engine='manifold')
assert b.volume<m.volume
save('notch',b,{'center_z_m':60,'span_length_m':8,'cutter_inner_y_m':edge-.8,'nominal_chord_cut_m':.8,'removed_volume_m3':float(m.volume-b.volume),'method':'closed-solid Boolean difference, not point deletion'})
(out/'defects.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
