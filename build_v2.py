from pathlib import Path
import json,math,hashlib
import numpy as np
import manifold3d as m
import trimesh
from PIL import Image,ImageDraw,ImageFont
R=Path(__file__).resolve().parent
P=dict(length=76.,width=46.,body_height=30.4,lid=1.8,wall=1.8,floor=1.8,radius=3.,fit=.25,
 esp=[4.,10.3,5.5,48.26,25.4,1.6],esp_component_height_from_bottom=5.7,
 imu=[27.,4.,13.8,36.,38.,1.6],imu_max_height_from_bottom=5.,
 gps=[30.,6.5,22.4,40.64,32.9946,1.6],gps_max_height_from_bottom=6.5,
 esp_antenna=[4.,10.3,12.,35.7],esp_added_electronics_exclusion=[0.,0.,27.,46.],
 gps_added_electronics_exclusion=[63.,21.,78.,38.],
 distribution=[37.,19.5,2.3,14.,7.,1.6],cable_diameter=3.5,
 board_pcb_height_status='Unpublished component/header assembled heights: engineering allowances, not measurements',
 dimension_status='REFERENCE_DERIVED_VARIANT_TOLERANT_NOT_PHYSICALLY_FIT_TESTED')
pfile=R/'parameters.json'
if pfile.exists(): P.update(json.loads(pfile.read_text()))
pfile.write_text(json.dumps(P,indent=2)+'\n')
L,W,H,T,F=P['length'],P['width'],P['body_height'],P['wall'],P['floor']; fit=P['fit']
class S:
 def __init__(self,a,sc):self.a=a;self.sc=sc
 def __add__(self,o):return S(self.a+o.a,'union(){'+self.sc+o.sc+'}')
 def __sub__(self,o):return S(self.a-o.a,'difference(){'+self.sc+o.sc+'}')
 def __and__(self,o):return S(self.a^o.a,'intersection(){'+self.sc+o.sc+'}')
 def shift(self,x,y,z):return S(self.a.translate((x,y,z)),f'translate([{x},{y},{z}]){{{self.sc}}}')
def box(x,y,z,a,b,c):return S(m.Manifold.cube((a,b,c)).translate((x,y,z)),f'translate([{x},{y},{z}])cube([{a},{b},{c}]);')
def cyl(x,y,z,r,h,n=24):return S(m.Manifold.cylinder(h,r,circular_segments=n).translate((x,y,z)),f'translate([{x},{y},{z}])cylinder(h={h},r={r},$fn={n});')
def rr(x,y,z,a,b,c,r=2):
 sec=m.CrossSection.square((a-2*r,b-2*r)).offset(r,circular_segments=24)
 return S(sec.extrude(c).translate((x+r,y+r,z)),f'translate([{x+r},{y+r},{z}])linear_extrude({c})offset(r={r},$fn=24)square([{a-2*r},{b-2*r}]);')
def ycyl(x,y,z,r,h):
 a=m.Manifold.cylinder(h,r,circular_segments=24).rotate((90,0,0)).translate((x,y,z))
 return S(a,f'translate([{x},{y},{z}])rotate([90,0,0])cylinder(h={h},r={r},$fn=24);')
def union(xs):
 s=xs[0]
 for q in xs[1:]:s=s+q
 return s

def slot(x,y,z,l,w,h):return rr(x,y,z,l,w,h,min(l,w)/2-.001)
def ringframe(x,y,z,a,b,c,t=2):return rr(x,y,z,a,b,c,1.8)-rr(x+t,y+t,z-.2,a-2*t,b-2*t,c+.4,.4)
def bolthole(s,x,y,z,h):return s-cyl(x,y,z,1.15,h)
# Plastic body and separate positive locating lid; all PCB retention removable.
body=rr(0,0,0,L,W,H,3)-rr(T,T,F,L-2*T,W-2*T,H+1,1.2)
bosses=[(3.5,3.5),(L-3.,3.),(3.5,W-3.5)]
for x,y in bosses:
 body=body+cyl(x,y,F,2.9,H-F)
 body=body-cyl(x,y,H-8,1.15,9)
 body=body-cyl(x,y,H-5.4,2.5,1.8,6)
 # Open nut insertion throat facing case interior. Nylon M2 nuts near antennas.
 body=body-box(x-2.05,y if y<W/2 else y-4,H-5.4,4.1,4,1.8)
# PCB support fixing bosses and through-fastener holes. No fabricated PCB holes.
mounts=[(19.,7.4),(44.,7.4),(19.,38.6),(44.,38.6), # ESP cradle
        (24.,4.2),(66.,4.2),(24.,41.8),(66.,30.), # IMU removable frame
        (33.,2.8),(57.,2.8),(33.,43.2)] # GPS wall-ledges outside lower PCBs
# towers union into floor; GPS fourth screw only in upper frame, not below antenna region
for i,(x,y) in enumerate(mounts):
 if i>=8: continue
 h=.2 if i<4 else 10.0
 body=body+cyl(x,y,F,3.2,h)
 body=body-cyl(x,y,-.1,1.15,F+h+.3)
 if i<4:body=body-cyl(x,y,-.02,2.5,1.7,6)
 else:
  body=body-cyl(x,y,2.2,2.5,1.7,6)
  body=body-box(x if x<40 else x-5.,y-2.2,2.2,5.,4.4,1.7)
# GPS support comes from wall ledges, never through the lower IMU/ESP boards.
for x,y in mounts[8:]:
 body=body+box(x-3.,1.8 if y<23 else 42.,17.8,6.,2.2,3.)
 # Wall ledge is a bearing only, frame secured with horizontal countersunk M2 screws.
 direction=1 if y<23 else -1
 sy=5.2 if y<23 else W+.2
 body=body-ycyl(x,sy,22.2,1.1,5.4)
 body=body-ycyl(x,.8 if y<23 else W,22.2,2.,.8)
# Dedicated wire-only power feed, route beneath and away from GPS ANT.
port=box(L-3,13.5,4.0,5,5,5)
body=body-port
# Two screws secure a molded cable clamp; bolt force stays in plastic, not solder joints.
for x,y in [(61.,12.),(61.,20.)]:
 body=body+cyl(x,y,F,2.4,2.5)
 body=body-cyl(x,y,-.1,1.15,5)
 body=body-cyl(x,y,2.2,2.5,1.7,6)
 body=body-box(x-5.,y-2.2,2.2,5.,4.4,1.7)
# Two integral wire combs near electronics side, no wire anchors inside RF strip.
for x in []:
 body=body+box(x,3.0,1.7,1.6,10.,2.3)
 for yy in [5.,7.,9.,11.]:body=body-box(x-.1,yy-.45,3.,1.8,.9,2.)
# Distribution board retained at4 corners, below pin-free central ESP underside.
for x in [35.5,51.05]:
 for y in [19.,26.5]:
  body=body+box(x,y,1.7,1.,1.,3.0)
  body=body+box(35.5 if x<40 else 50.4,y,4.6,1.7,1.,.35)
# Insulating support nubs at board corners: PCB bottom2.3mm, 0.5mm above floor.
for x in [37.,49.5]:
 for y in [19.5,25.]:body=body+box(x,y,1.7,1.5,1.5,.6)

lid=rr(0,0,0,L,W,P['lid'],3)
skirt=ringframe(T+.3,T+.3,-2.2,L-2*(T+.3),W-2*(T+.3),2.3,1.0)
for x,y in bosses:skirt=skirt-cyl(x,y,-2.5,3.4,3)
lid=lid+skirt
for x,y in bosses:
 lid=lid-cyl(x,y,-2.5,1.15,6)
 cs=m.Manifold.cylinder(1.15,1.1,2.05,circular_segments=24).translate((x,y,P['lid']-1.15))
 lid=lid-S(cs,f'translate([{x},{y},.65])cylinder(h=1.15,r1=1.1,r2=2.05,$fn=24);')
# Shallow embossed geometry SKY arrow, not metal/foil.
tri=m.CrossSection([[(L-16,25),(L-8,25),(L-12,31)]]).extrude(.35)
lid=lid-S(tri.translate((0,0,P['lid']-.3)),'translate([0,0,1.5])linear_extrude(.35)polygon([[62,25],[70,25],[66,31]]);')
# ESP factory headers preserved; underside tails must fit the 3.7mm cavity.
# Two independently adjustable rails: slots allow lateral/axial screw preload against hard datums.
def esp_rail(upper=False):
 y=34.9 if upper else 7.5
 s=box(16.,y,2.,39.,3.6,1.)
 wy=35.85 if upper else 9.55
 lipy=35.05 if upper else 10.15
 s=s+box(16.,wy,2.,39.,.75,5.65)+box(16.,lipy,7.2,39.,1.0,.45)
 for x in [19.,44.]:
  cy=38.6 if upper else 7.4
  s=s+cyl(x,cy,2.,2.4,1.)
  s=s-slot(x-1.1,cy-1.6,1.8,2.2,3.2,1.4)
 sy=35.05 if upper else 9.55
 s=s+box(3.4,sy,2.,12.8,1.0,1.)+box(3.4,sy,2.,.6,1.0,5.1)
 # USB-end axial stop integrated into each adjustable rail; no unsupported retainer screw.
 s=s+box(52.31,sy,2.,.8,1.0,5.65)
 return s
esp_lower=esp_rail()-box(28.3,7.3,1.9,2.2,4.0,1.15);esp_upper=esp_rail(True);esp=esp_lower+esp_upper
# IMU fixed-to-case frame: lower plane does not touch any package.
imu_frame=ringframe(22.,2.,11.8,46.,42.,1.6,2.)
for x,y in mounts[4:8]:imu_frame=bolthole(imu_frame+cyl(x,y,11.8,2.2,1.6),x,y,11.6,2.)
# Slots provide positive screw adjustment for two source-envelope shoe sizes.
for y in [3.5,42.5]:
 imu_frame=imu_frame+box(25.,y-1.25,11.8,39.,2.5,1.6)
 imu_frame=imu_frame-slot(28.,y-1.1,11.6,34.,2.2,2.)
# Shoe alternatives share frame screws; they are NOT both installed.
def imu_shoe(bl,bw):
 x=27.;y=(W-bw)/2;z=13.4
 # Independent dedicated shoes, each with four hard corner datums; screws outside X edges.
 left=x-3.5;right=x+bl+3.5
 seats=[]
 for xx,yy,sx,sy in [(x,y,1,1),(x+bl,y,-1,1),(x,y+bw,1,-1),(x+bl,y+bw,-1,-1)]:
  ax=xx if sx>0 else xx-3.5;ay=yy if sy>0 else yy-3.5
  q=box(ax,ay,z,3.5,3.5,.4)
  q=q+box(xx-.8 if sx>0 else xx,ay,z,.8,3.5,2.)
  q=q+box(ax,yy-.8 if sy>0 else yy,z,3.5,.8,2.)
  q=q+box(xx-.8 if sx>0 else xx,yy-.8 if sy>0 else yy,z,.8,.8,2.)
  if sx<0:
   q=q+box(xx,ay,z,.8,3.5,2.75)+box(xx-.8,ay,15.55,1.6,3.5,.6)
  cx=xx-3.5 if sx>0 else xx+3.5;cy=yy+1.8*sy
  q=q+box(min(cx-1.8,ax),ay,11.8,abs(cx-ax)+3.6,3.5,1.6)
  
  seats.append(q)
 s=union(seats)
 for xx in [left-1.5,right-1.5]:s=s+box(xx,y+1.,11.8,3.,bw-2.,1.6)
 # Two underside braces; 0.4mm non-contact gap under actual PCB except four corner seats.
 for yy in [y+1.,y+bw-2.5]:s=s+box(left-1.5,yy,11.8,bl+10.,1.5,1.6)
 for cy in [y+6.,y+bw-6.]:
  s=s+cyl(23.5,cy,11.8,2.0,3.6)-cyl(23.5,cy,11.6,.85,4.)
 return s
imu_large=imu_shoe(36.,38.)+imu_frame;imu_small=imu_shoe(22.86,25.4)+imu_frame
for xx,yy in mounts[4:8]:
 imu_large=imu_large-cyl(xx,yy,11.6,1.15,2.0)
 imu_small=imu_small-cyl(xx,yy,11.6,1.15,2.0)
# Routed SPI riser clearance through underside shoe arm, away from PCB edge and RF region.
imu_large=imu_large-cyl(64.8,39.8,11.6,1.1,5.8)
for cy in [10.,36.]:imu_large=imu_large-cyl(23.5,cy,11.6,.85,4.5)
for cy in [16.3,29.7]:imu_small=imu_small-cyl(23.5,cy,11.6,.85,4.5)
# Removable top corner plate with slotted screw; tapered tip bears only 1mm corner rim.
imu_clamp=union([box(0,0,0,3.5,8.,1.6),box(0,0,0,7.,3.5,1.6)])-cyl(1.5,6.,-.1,1.1,2.)
imu_clamp_upper=S(imu_clamp.a.mirror((0,1,0)).translate((0,8,0)),"translate([0,8,0])mirror([0,1,0]){"+imu_clamp.sc+"}")
# GPS frame follows exact SparkFun mounting pattern. No supporting copper/metal under ANT.
gx,gy,gz,gl,gw,_=P['gps']; gpsholes=[(gx+a,gy+b)for a,b in [(2.54,2.54),(38.1,2.54),(2.54,30.4546),(38.1,30.4546)]]
gps=union([box(gx+.5,gy+.7,19.8,gl-1.,3.,1.4),box(gx+.5,gy+gw-3.7,19.8,gl-1.,3.,1.4),box(gx+.5,gy+.7,19.8,3.,gw-1.4,1.4)])
for x,y in gpsholes:
 gps=gps+cyl(x,y,19.0,2.7,2.4)
 gps=gps-cyl(x,y,18.9,.85,2.7)
# Wall-bearing ears stop0.1mm short of inner wall; no vertical screw collision with lower PCBs.
for x,y in mounts[8:]:
 if y<23:
  gps=gps+box(x-2.,1.9,19.8,4.,8.0,1.4)+box(x-2.,1.9,19.8,4.,3.9,2.8)
  gps=gps-ycyl(x,5.9,21.2,.85,4.1)
 else:
  gps=gps+box(x-2.,36.5,19.8,4.,7.6,1.4)+box(x-2.,40.2,19.8,4.,3.9,2.8)
  gps=gps-ycyl(x,44.2,21.2,.85,4.1)
for xx,yy in gpsholes:gps=gps-cyl(xx,yy,18.9,.85,2.7)
#4nylonM2x4screws thread into pre-tapped2.4mm plastic posts; no loose nuts below.
gps=gps.shift(0,0,1.)
# Wire cable clamp halves are outside the chip keepout and grip insulation only.
clamp_base=box(0,0,0,12.,12.,2.)
clamp_top=box(0,0,0,12.,12.,3.)
for yy in [2.,10.]:
 clamp_base=clamp_base-cyl(2.,yy,-.1,1.15,2.4)
 clamp_top=clamp_top-cyl(2.,yy,-.1,1.15,3.4)
# cable groove runs in X, with small ribs; 3.5mm cable nominal, screw preload adjustable
cut=m.Manifold.cylinder(15.,P['cable_diameter']/2,circular_segments=24).rotate((0,90,0)).translate((-1.,6.,0.))
clamp_base=S(clamp_base.a-cut.translate((0,0,2)), 'difference(){'+clamp_base.sc+'translate([-1,6,2])rotate([0,90,0])cylinder(h=15,r=1.75,$fn=24);}')
clamp_top=S(clamp_top.a-cut,clamp_top.sc) # SCAD groove appended explicitly below
clamp_top.sc='difference(){'+clamp_top.sc+'translate([-1,6,0])rotate([0,90,0])cylinder(h=15,r=1.75,$fn=24);}'
# Distribution board top retaining bridge, screw hole does not rely on perfboard holes.
dist_clip=ringframe(36.6,19.3,3.95,14.4,7.4,.6,.8)-box(36.5,21.,3.8,2.,4.,1.)
# Test coupons are manufacturing aids, not another measurement request.
esp_coupon=(esp & box(16.,0.,1.,10.,46.,8.))+box(16.,7.5,2.,1.,31.1,1.)
spacer=cyl(0,0,0,2.4,1.)-cyl(0,0,-.1,1.15,1.2)
parts=dict(body=body,lid=lid,esp38_datum_rail=esp_lower,esp38_adjustable_rail=esp_upper,imu_shoe_seller_38x36=imu_large,imu_shoe_reference_25_4x22_86=imu_small,imu_corner_clamp_lower=imu_clamp,imu_corner_clamp_upper=imu_clamp_upper,gps15733_three_point_frame=gps,power_cable_clamp_base=clamp_base,power_cable_clamp_top=clamp_top,distribution_locking_cover=dist_clip,esp_edge_fit_coupon=esp_coupon,m2_spacer_1mm=spacer)
# Verify individual solid meshes. Keep assembly coordinates in separate STL.
(R/'stl').mkdir(exist_ok=True);(R/'preview').mkdir(exist_ok=True)
for old in (R/'stl').glob('*.stl'):old.unlink()
verification=[]
for name,s in parts.items():
 if s.a.status()!=m.Error.NoError:raise RuntimeError((name,s.a.status()))
 a=s.a.to_mesh();me=trimesh.Trimesh(np.asarray(a.vert_properties)[:,:3],np.asarray(a.tri_verts),process=True)
 if not(me.is_watertight and me.is_winding_consistent and me.volume>0 and len(s.a.decompose())==1):
  edges=me.edges_unique[np.bincount(me.edges_unique_inverse)!=2]
  print("BAD_EDGES",name,me.vertices[edges].tolist()[:30]);print("COMPONENTS",[(q.volume(),q.bounding_box())for q in s.a.decompose()])
  raise RuntimeError((name,len(s.a.decompose()),me.is_watertight,me.is_winding_consistent,me.volume))
 if name in ('lid','power_cable_clamp_top'):me.apply_transform(trimesh.transformations.rotation_matrix(math.pi,[1,0,0]))
 me.apply_translation(-me.bounds[0]);path=R/'stl'/f'{name}.stl';me.export(path)
 verification.append(dict(part=name,watertight=bool(me.is_watertight),positive_volume=bool(me.volume>0),consistent_normals=bool(me.is_winding_consistent),components=len(s.a.decompose()),dimensions_mm=np.round(me.extents,4).tolist(),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
# Editable OpenSCAD exact generated CSG; regenerate parametric inputs with this Python builder.
sc=['// MERSAD V2 millimetres. Canonical editable parameters.json + build_v2.py.\n// Generated native CSG (not imported STL). choose part name below.\npart="body";\n']
for name,s in parts.items():sc.append(f'module {name}(){{{s.sc}}}\n')
for i,name in enumerate(parts):sc.append(('if'if i==0 else'else if')+f'(part=="{name}"){name}();\n')
(R/'MersadCustomV2.scad').write_text(''.join(sc))
# Assembly solid checks: intentional contacts are zero-volume boundaries.
assembled={'body':body,'esp_lower':esp_lower,'esp_upper':esp_upper,'imu_shoe_large':imu_large,'gps_frame':gps}
collisions=[]
for i,(a,sa)in enumerate(assembled.items()):
 for b,sb in list(assembled.items())[i+1:]:
  v=(sa.a^sb.a).volume()
  if v>1e-4:collisions.append({'parts':[a,b],'intersection_mm3':round(v,6)})
# PCB and maximum top-side component envelopes (not exact chip CAD).
boards={'ESP38':box(*P['esp']),'IMU_seller_envelope':box(*P['imu']),'GPS15733':box(*P['gps']),'3V3_GND_distribution':box(*P['distribution'])}
for xx,yy in gpsholes:boards['GPS15733']=boards['GPS15733']-cyl(xx,yy,P['gps'][2]-.1,1.225,1.8)
rf=P['gps_added_electronics_exclusion'];gpsrf=box(rf[0],rf[1],0,rf[2]-rf[0],rf[3]-rf[1],H)
ber=P['esp_added_electronics_exclusion'];blerf=box(ber[0],ber[1],0,ber[2]-ber[0],ber[3]-ber[1],H)
rfchecks={'no_added_PCB_in_GPS_ANT_engineering_exclusion':all((v.a^gpsrf.a).volume()<1e-6 for k,v in boards.items()if k!='GPS15733'),
'no_added_PCB_in_ESP_15mm_front_exclusion':all((v.a^blerf.a).volume()<1e-6 for k,v in boards.items()if k!='ESP38')}
# Routing representative wire bundles: exact terminal labels are in harness.csv, paths are mechanical channels.
def tube(path,r=.4):
 out=[]
 for a,b in zip(path,path[1:]):
  a=np.array(a);b=np.array(b);d=b-a;ln=np.linalg.norm(d)
  z=np.array([0.,0.,1.]); axis=np.cross(z,d/ln);angle=math.degrees(math.acos(float(np.dot(z,d/ln))))
  s=m.Manifold.cylinder(float(ln),r,circular_segments=12)
  # Quaternion-free Rodrigues transform maps cylinder Z into segment vector.
  u=d/ln;v=np.cross([0,0,1],u);c=float(u[2]);K=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
  rot=np.eye(3)+K+K@K/(1+c)if c>-.999999 else np.diag([1,-1,-1])
  tr=np.column_stack([rot,a]);out.append(s.transform(tr))
 for a in path:out.append(m.Manifold.sphere(r,12).translate(a))
 q=out[0]
 for s in out[1:]:q=q+s
 return S(q,'')
wires={
 'USB5V_captured_lead':tube([(76,16,6.3),(58,16,6.3)],1.7),
 'USB5V_to_VIN':tube([(58,16,6.3),(56,6,8.5),(49,5,8.5),(49,11.57,8.5)],.55),
 'GPS_four_wire_bundle':tube([(23,11.57,8.5),(19.7,12,8.5),(19.7,12,25.5),(24,22.0956,25.5),(31,22.0956,25.5)],.75),
 'IMU_SPI_bundle_left':tube([(22,34.43,8.5),(19.7,33,8.5),(19.7,33,16.4),(28,33,16.4)],.85),
 'IMU_SPI_bundle_under':tube([(46,34.43,8.5),(47,37,10),(58,37,10),(64.8,39.8,10),(64.8,39.8,17.1),(61,39.8,17.1),(61,37,17.1)],.85),
 'power_star_to_ESP':tube([(42,22,4.6),(29.4,22,4.6),(29.4,20,2.4),(29.4,6.5,2.4),(29.4,6.5,8.5),(30.67,11.57,8.5)],.3),
 'power_star_to_IMU':tube([(44,24,4.6),(29.4,24,4.6),(29.4,20,2.4),(29.4,6.5,2.4),(29.4,6.5,8.5),(29.4,8.5,8.5),(19.7,8.5,8.5),(19.7,8.5,19.),(28,10,19.)],.3)}

for key in ['power_star_to_ESP','power_star_to_IMU']:
 orig=wires[key]
 wires[key]=orig.shift(-.4,0,0)+orig.shift(.4,0,0)
wirechecks={name:dict(GPS_RF_intersection_mm3=round((s.a^gpsrf.a).volume(),6),ESP_RF_intersection_mm3=round((s.a^blerf.a).volume(),6))for name,s in wires.items()}
# All represented wires except ESP's own near-header terminus remain outside chip ANT prism.
# Wire routing geometry contacts solder terminals intentionally; no fake exact terminal coordinates claimed.
report=dict(status=P['dimension_status'],outer_mm=[L,W,H+P['lid']],old_outer_mm=[84,56,38.2],volume_reduction_percent=round(100*(1-L*W*(H+P['lid'])/(84*56*38.2)),1),mesh_checks=verification,solid_collisions=collisions,RF_checks=rfchecks,representative_bundle_RF_checks=wirechecks,
 minimum_wall_mm=T,floor_mm=F,lid_fit_per_side_mm=.3,fasteners='M2; nylon mandatory at GPS/support/antenna-side positions; captive nuts/torque hand-tight only',
 gaps_mm={'ESP_max_top_to_IMU_frame':11.8-(5.5+5.7),'IMU_max_top_to_GPS_frame':20.8-(13.8+5.),'GPS_max_top_to_lid':H-(22.4+6.5)},
 physical_checks=dict(printed=False,actual_fit=False,vibration=False,RF=False,thermal=False,weatherproof=False),
 caveats=['Seller IMU drawing38x36mm conflicts with scale/pitch; interchangeable dedicated shoe also provided for reference25.4x22.86. Actual clone hole coordinates NEVER assumed.','PCB/socket/header assembled heights are conservative engineering allowances, not measured actual heights.','ESP factory headers retained; solder taps/trimmed pin ends require inspection for shorts and clearance.','ESP mounting uses tiny outer edge lips away from the RF region, no invented PCB mounting holes.','M2 printed prototype holes may need drill/ream; do not force screw through electronics.','SCAD exact CSG generated but OpenSCAD executable not available to recompile it; STL mesh checks use canonical Manifold builder.','Wiring geometry shows routed bundles; inspect each actual terminal against harness.csv, not geometric bundle endpoints.'])
(R/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
# CPU-render actual solid triangles, no AI imagery or decorative fake hardware.
FONT='/System/Library/Fonts/Supplemental/Arial.ttf'
def font(n):return ImageFont.truetype(FONT,n)
def render(items,out,title,subtitle):
 im=Image.new('RGB',(1600,1150),'#f5f4f8');d=ImageDraw.Draw(im)
 # Isometric orthographic, view from USB/front corner. Z is the true stack direction.
 M=np.array([[.866,-.5,0],[.26,.45,-.85],[.4,.69,.60]])
 faces=[];allp=[]
 for s,color,shift in items:
  me=s.a.to_mesh();v=np.asarray(me.vert_properties)[:,:3]+np.array(shift);proj=v@M.T;allp.extend(proj[:,:2])
  for f in np.asarray(me.tri_verts):faces.append((float(proj[f,2].mean()),proj[f,:2],v[f],color))
 pts=np.array(allp);lo=pts.min(0);hi=pts.max(0);scale=min(1380/(hi[0]-lo[0]),820/(hi[1]-lo[1]));offset=np.array([800,650])-(lo+hi)/2*scale
 for _,q,v,c in sorted(faces,key=lambda a:a[0]):
  n=np.cross(v[1]-v[0],v[2]-v[0]);ln=np.linalg.norm(n);shade=.78+.22*abs(float(n@np.array([.4,-.3,.85])/ln))if ln else.8
  rgb=tuple(int(int(c[i:i+2],16)*shade)for i in (1,3,5));d.polygon([tuple(p*scale+offset)for p in q],fill=rgb)
 d.text((70,35),title,font=font(38),fill='#211c36');d.text((70,88),subtitle,font=font(21),fill='#6c637e')
 d.text((70,1090),'REFERENCE-DERIVED / adjustable inserts / physical fit and RF validation pending',font=font(20),fill='#5a4c70')
 im.save(R/'preview'/out)
colors={'body':'#b8b1c7','esp_cradle':'#7d62b2','imu_frame':'#8e75bb','imu_shoe_large':'#a88fd0','gps_frame':'#b59bcf'}
# Cut-away body half to reveal retention inside.
cutbody=body-box(0,0,6,L,19,H)
main=[(cutbody,'#b8b1c7',(0,0,0)),(esp,'#7d62b2',(0,0,0)),(imu_large,'#a88fd0',(0,0,0)),(gps,'#b59bcf',(0,0,0))]
main.extend((s,{'ESP38':'#243b43','IMU_seller_envelope':'#34323b','GPS15733':'#bb383e','3V3_GND_distribution':'#ac7f49'}[k],(0,0,0))for k,s in boards.items())
main.extend((s,'#d89227'if'USB'in k else'#3d9aab',(0,0,0))for k,s in wires.items())
render(main,'assembled-cutaway.png','MERSAD V2 | 76 x 46 x 32.2 mm','Real CAD geometry cutaway: retained ESP38 / fixed IMU shoe / SparkFun GPS15733 / captured 5 V lead')
expl=[(body,'#b8b1c7',(0,0,0)),(esp,'#7d62b2',(0,0,12)),(boards['ESP38'],'#243b43',(0,0,12)),(imu_large,'#a88fd0',(0,0,28)),(boards['IMU_seller_envelope'],'#34323b',(0,0,28)),(gps,'#b59bcf',(0,0,44)),(boards['GPS15733'],'#bb383e',(0,0,44)),(lid,'#b8b1c7',(0,0,100))]
render(expl,'exploded-assembly.png','MERSAD V2 | independent secured tiers','Base + ESP edge cradle + IMU interchangeable shoe + verified-hole GPS frame + locating lid')
# Plan diagram with independent layer views avoids overlapping labels.
im=Image.new('RGB',(1700,1060),'#f5f4f8');d=ImageDraw.Draw(im)
d.text((50,25),'MERSAD V2 | actual board reference dimensions and routing',font=font(32),fill='#211c36')
sc=7.7
for idx,(name,b)in enumerate(dict(ESP38=P["esp"],IMU_seller_envelope=P["imu"],GPS15733=P["gps"]).items()):
 if idx==3:break
 ox=55+idx*550;oy=175
 def rect(b,col):
  x,y,z,l,w,h=b;d.rectangle((ox+x*sc,oy+y*sc,ox+(x+l)*sc,oy+(y+w)*sc),fill=col,outline='#30283c',width=2)
 # separate plan scale fits 78mm in 550? use6.2
 sc=6.2
 d.rounded_rectangle((ox,oy,ox+L*sc,oy+W*sc),radius=16,outline='#7d748b',width=3)
 rect(b, ['#b4ced5','#c0b5ce','#e1a3a5'][idx]);d.text((ox,105),name,font=font(25),fill='#211c36');d.text((ox,140),f'{b[3]:g} x {b[4]:g} mm | PCB bottom {b[2]:g} mm',font=font(18),fill='#665a76')
 r=P['esp_antenna']if idx==0 else P['gps_added_electronics_exclusion']if idx==2 else None
 if r:
  d.rectangle((ox+r[0]*sc,oy+r[1]*sc,ox+r[2]*sc,oy+r[3]*sc),outline='#d38b00',width=4)
 if idx==0:d.text((ox+10,oy+W*sc+20),'ANT left / MicroUSB right (service)',font=font(18),fill='#6d4900')
 if idx==1:d.text((ox,oy+W*sc+20),'Seller36 x 38 rotated; reference shoe22.86 x25.4',font=font(18),fill='#665a76')
 if idx==2:d.text((ox,oy+W*sc+20),'Chip ANT keepout: no lower added PCB/wires',font=font(18),fill='#6d4900')
for j,s in enumerate(['Main power: captured USB-A 5 V lead -> ESP VIN/5V + GND. Disconnect before service MicroUSB.',
'Stack: floor1.8 / ESP PCB5.5 / IMU PCB13.8 / GPS PCB22.4 / lid underside30.4 mm.',
'ESP cradle grips outer PCB rim. IMU uses corner seats + screw clamps. GPS uses official4 holes.',
'Short soldered harness stays in channels. No breadboard, long Dupont adapters or battery inside.',
'IMU seller38x36 image conflicts with pitch scale: two positively retained shoe profiles provided.',
'Height/component envelopes are engineering allowances. Print edge/shoe coupons first; do not force fit.']):
 d.text((60,600+j*59),s,font=font(23),fill='#45394f')
im.save(R/'preview'/'dimensioned-layout.png')
print(json.dumps({'outer':report['outer_mm'],'reduction':report['volume_reduction_percent'],'collisions':collisions,'RF':rfchecks,'wireRF':wirechecks,'parts':len(parts)},indent=2))
