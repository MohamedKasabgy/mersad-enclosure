# CPU z-buffer renderer of verified native CAD meshes; no AI images, no whole-board photo scaling.
import check_assembly as a
import build_v2 as c
import numpy as np
from PIL import Image,ImageDraw
import ast,json,importlib.metadata
R=c.R
M=np.array([[.866025,-.5,0],[.3,.519615,-.8],[.4,.69282,.6]])
def render(items,file,title,subtitle,labels):
 ww,hh=1600,1150; pix=np.full((hh,ww,3),[245,244,248],np.uint8);buf=np.full((hh,ww),-1e30)
 converted=[];points=[]
 for sol,col,shift in items:
  me=sol.a.to_mesh();v=np.asarray(me.vert_properties)[:,:3]+shift;pr=v@M.T;points.extend(pr[:,:2]);converted.append((v,pr,np.asarray(me.tri_verts),col))
 pts=np.array(points);lo=pts.min(0);hi=pts.max(0);sc=min(1420/(hi[0]-lo[0]),800/(hi[1]-lo[1]));off=np.array([800,650])-(lo+hi)/2*sc
 light=np.array([.3,-.4,.85]);light/=np.linalg.norm(light)
 for v,p,f,col in converted:
  xy=p[:,:2]*sc+off;rgb=np.array([int(col[i:i+2],16)for i in(1,3,5)])
  for face in f:
   q=xy[face];dep=p[face,2];x0=max(0,int(np.floor(q[:,0].min())));x1=min(ww-1,int(np.ceil(q[:,0].max())));y0=max(0,int(np.floor(q[:,1].min())));y1=min(hh-1,int(np.ceil(q[:,1].max())))
   if x1<x0 or y1<y0:continue
   den=(q[1,1]-q[2,1])*(q[0,0]-q[2,0])+(q[2,0]-q[1,0])*(q[0,1]-q[2,1])
   if abs(den)<1e-8:continue
   xx,yy=np.meshgrid(np.arange(x0,x1+1)+.5,np.arange(y0,y1+1)+.5)
   u=((q[1,1]-q[2,1])*(xx-q[2,0])+(q[2,0]-q[1,0])*(yy-q[2,1]))/den
   vv=((q[2,1]-q[0,1])*(xx-q[2,0])+(q[0,0]-q[2,0])*(yy-q[2,1]))/den;w=1-u-vv
   zz=u*dep[0]+vv*dep[1]+w*dep[2];active=(u>=-1e-7)&(vv>=-1e-7)&(w>=-1e-7)&(zz>buf[y0:y1+1,x0:x1+1])
   n=np.cross(v[face[1]]-v[face[0]],v[face[2]]-v[face[0]]);ln=np.linalg.norm(n);shade=.68+.32*abs(float(n@light/ln))if ln else .8
   buf[y0:y1+1,x0:x1+1][active]=zz[active];pix[y0:y1+1,x0:x1+1][active]=(rgb*shade).astype(np.uint8)
 im=Image.fromarray(pix);d=ImageDraw.Draw(im);d.text((55,30),title,font=c.font(36),fill='#211c36');d.text((55,80),subtitle,font=c.font(20),fill='#6c637e')
 for i,(color,text)in enumerate(labels):
  y=1020+i*29;d.rectangle((60,y+3,75,y+18),fill=color);d.text((88,y),text,font=c.font(19),fill='#493b56')
 im.save(R/'preview'/file)
# Cut both near walls to show all retention and internal wiring, not transparent make-believe.
cut=c.body-c.box(0,25,5,c.L,c.W-25,c.H)-c.box(56,0,8,c.L-56,c.W,c.H)
clamps=[(a.solids['imu_corner_clamp_1'],'#a88fd0',(0,0,0)),(a.solids['imu_corner_clamp_2'],'#a88fd0',(0,0,0))]
boardcols={'ESP38':'#224c58','IMU_seller_envelope':'#38333f','GPS15733':'#b53641','3V3_GND_distribution':'#bd8542'}
assembly=[(cut,'#c0b8d0',(0,0,0)),(c.esp,'#8365b5',(0,0,0)),(c.imu_large,'#a88fd0',(0,0,0)),(c.gps,'#b59bcf',(0,0,0)),(a.solids['cable_clamp_base'],'#a88fd0',(0,0,0)),(a.solids['cable_clamp_top'],'#a88fd0',(0,0,0))]+clamps
assembly += [(s,boardcols[k],(0,0,0))for k,s in c.boards.items()]
assembly += [(s,'#e6a330'if'USB'in k else'#238e9f',(0,0,0))for k,s in c.wires.items()]
assembly += [(s,'#f6eada',(0,0,0))for n,s in a.fasteners.items()if not n.startswith('lid_')]
render(assembly,'assembled-cutaway.png','MERSAD V2 | 76 x 46 x 32.2 mm','Verified nominal CAD arrangement. Board blocks show PCB envelopes; exact chip heights remain engineering allowances.',[('#a88fd0','Positive retention: 2 adjustable ESP rails / IMU shoe + 2 L clamps / GPS on 4 tapped posts'),('#e6a330','Captured external 5 V lead. Short internal wiring; no breadboard, battery or long Dupont loops.'),('#238e9f','GPS chip ANT opposite ESP antenna. Own ESP header wires enter 15 mm exclusion; RF test pending.')])
expl=[(c.body,'#c0b8d0',(0,0,0)),(c.esp,'#8365b5',(0,0,14)),(c.boards['ESP38'],'#224c58',(0,0,14)),(c.imu_large,'#a88fd0',(0,0,33)),(c.boards['IMU_seller_envelope'],'#38333f',(0,0,33)),(c.gps,'#b59bcf',(0,0,54)),(c.boards['GPS15733'],'#b53641',(0,0,54)),(c.lid,'#c0b8d0',(0,0,112))]
render(expl,'exploded-assembly.png','MERSAD V2 | fixed component stack','Assembly order: captured power/starboard -> ESP38 -> selected IMUshoe -> GPSframe -> lid',[('#8365b5','Factory ESP header plastic supported; excess solder tails trimmed to 3 mm under PCB.'),('#a88fd0','ONE IMU shoe: seller 38 x 36 OR reference 25.4 x 22.86. Select by dry fit; never force PCB.'),('#b53641','GPS keeps original Qwiic plug, LEFT socket away from chip ANT. Header rows stay unpopulated.')])
# Open wiring-only view makes channels visible beneath the PCBs.
wireview=[(cut,'#d6cfe0',(0,0,0)),(c.esp,'#a58dc9',(0,0,0)),(c.imu_large,'#c5b6dc',(0,0,10)),(c.gps,'#d2c3df',(0,0,20))]
wireview +=[(s,'#e6a330'if'USB'in k else'#238e9f',(0,0,0))for k,s in c.wires.items()]
render(wireview,'internal-harness-section.png','MERSAD V2 | internal routed harness','Tiers lifted for visibility; wire paths are centerline channel envelopes, not pin-number coordinate maps.',[('#e6a330','5 V input stays separate from 3V3/GND star. Meter polarity and 5 V before VIN. One power input only.'),('#238e9f','GPS: SDA 21 / SCL 22. IMU: SCK 18 / MISO 19 / MOSI 23 / CS 27 / INT 32 / RST 33.'),('#a88fd0','IMU VIN + P0 + P1 and GPS 3V3 to ESP 3V3. BT / 3Vo unused. Terminal table: harness.csv.')])
# Mechanical route centerlines: suggested cut budget only, final short service slack determined in dry assembly.
tree=ast.parse((R/'build_v2.py').read_text());routes={}
for n in ast.walk(tree):
 if isinstance(n,ast.Assign)and any(isinstance(q,ast.Name)and q.id=='wires'for q in n.targets):
  for k,v in zip(n.value.keys,n.value.values):
   if isinstance(v,ast.Call):
    path=np.array(ast.literal_eval(v.args[0]),float);ln=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum());routes[ast.literal_eval(k)]={'CAD_centerline_mm':round(ln,1),'start_cut_budget_mm':int(np.ceil((ln+10)/5)*5),'note':'Representative bundle route; actualpin fanout/JST plug/trim allowance not metrologicallyverified. Dryfit beforefinalcut.'}
(R/'harness-route-lengths.json').write_text(json.dumps(routes,indent=2)+'\n')
(R/'requirements.txt').write_text('\n'.join(f'{n}=={importlib.metadata.version(n)}'for n in['numpy','trimesh','manifold3d','Pillow'])+'\n')
print('Final3Dpreviews rendered; checks passed.')

render([(c.body,'#b9aecb',(0,0,0)),(c.lid,'#a78fca',(0,0,c.H)),(c.tube([(76,16,6.3),(94,16,6.3)],1.7),'#c18a2d',(0,0,0))], 'closed-case.png','MERSAD V2 | compact enclosure','76 x 46 x 32.2 mm plastic envelope; cable bend outside this envelope.',[('#a78fca','Three countersunk lid screws; locating skirt; single mechanically captured external power lead.'),('#b9aecb','Reference-derived prototype. No physical print, fit, RF, vibration or weatherproof test performed.')])
