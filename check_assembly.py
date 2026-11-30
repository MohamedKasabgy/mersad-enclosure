import build_v2 as c
import json
solids={**c.assembled,'lid':c.lid.shift(0,0,c.H),'distribution_cover':c.dist_clip,'cable_clamp_base':c.clamp_base.shift(59,10,4.3),'cable_clamp_top':c.clamp_top.shift(59,10,6.3)}
boards=c.boards
results={'board_plastic':[],'mechanical_pairs':[],'wire_plastic':[]}
for n,s in boards.items():
 for k,v in solids.items():
  vol=(s.a^v.a).volume()
  if vol>1e-4: results['board_plastic'].append([n,k,round(vol,5)])
for i,(n,s)in enumerate(solids.items()):
 for k,v in list(solids.items())[i+1:]:
  vol=(s.a^v.a).volume()
  if vol>1e-4:results['mechanical_pairs'].append([n,k,round(vol,5)])
for n,s in c.wires.items():
 for k,v in solids.items():
  vol=(s.a^v.a).volume()
  if vol>1e-4:results['wire_plastic'].append([n,k,round(vol,5)])
print('FULL_CHECK',json.dumps(results,indent=2))
# Complete assembly checks including nominal fastener cores, factory header strips/tails and clamp plates.
# Pre-threaded posts: major thread deliberately bites plastic; core-cylinder checks avoid calling that a clash.
fasteners={}
def vert(name,x,y,z,length,head_z,head_r=1.8,head_h=1.4,core=.95):
 fasteners[name]=c.cyl(x,y,z,core,length)+c.cyl(x,y,head_z,head_r,head_h)
def nut(name,x,y,z):
 fasteners[name]=c.cyl(x,y,z,2.3094,1.6,6)-c.cyl(x,y,z-.1,1.05,1.8)
for i,(x,y)in enumerate(c.bosses):
 cone=c.m.Manifold.cylinder(1.1,1.05,2.,circular_segments=24).translate((x,y,c.H+.7))
 fasteners[f'lid_screw_{i}']=c.cyl(x,y,c.H+c.P["lid"]-8.,.95,6.9)+c.S(cone,'')
 nut(f'lid_nut_{i}',x,y,c.H-5.3)
for i,(x,y)in enumerate(c.mounts[:4]):
 vert(f'esp_rail_screw_{i}',x,y,0.,3.,3.)
 nut(f'esp_nut_{i}',x,y,.05)
for i,(x,y)in enumerate(c.mounts[4:8]):
 vert(f'imu_shoe_screw_{i}',x,y,1.4,12.,13.4)
 nut(f'imu_nut_{i}',x,y,2.25)
# Two corner clamps on left; molded hoods capture opposite corners.
solids['imu_corner_clamp_1']=c.imu_clamp.shift(22.,4.,15.4)
solids['imu_corner_clamp_2']=c.imu_clamp_upper.shift(22.,34.,15.4)
for i,y in enumerate([10.,36.]):vert(f'imu_clamp_screw_{i}',23.5,y,12.,5.,17.,core=.85)
for i,(x,y)in enumerate(c.gpsholes):vert(f'gps_pcb_screw_{i}',x,y,20.,4.,24.,core=.85)
for i,(x,y)in enumerate(c.mounts[8:]):
 sy=5. if y<23 else 46.
 sh=c.ycyl(x,sy,22.2,.85,4.2)
 # Flat head is represented within the0.8mm wall counterbore, no protrusion.
 sh=sh+c.ycyl(x,.8 if y<23 else 46.,22.2,1.8,.8)
 fasteners[f'gps_side_screw_{i}']=sh
for i,y in enumerate([12.,20.]):
 vert(f'power_clamp_screw_{i}',61.,y,1.3,8.,9.3)
 nut(f'power_clamp_nut_{i}',61.,y,2.25)
# Installed factory headers: plastic2.5mm thickness beneath board, solder tails trimmed<=3mm.
headers={}
for row,y in enumerate([11.57,34.43]):
 headers[f'esp_header_plastic_{row}']=c.box(4.5,y-1.15,3.,47.26,2.3,2.5)
 for k in range(19):
  x=5.27+2.54*k
  headers[f'esp_tail_{row}_{k}']=c.box(x-.32,y-.32,2.5,.64,.64,3.)
# Components use inset package envelopes: clear bare PCB rim/corners intentionally reserved for mounts.
components={
 'esp_components_allowance':c.box(12.5,12.0,7.1,36.,22.,4.1),
 'imu_components_allowance':c.box(30.5,7.5,15.4,29.,31.,3.4),
 'gps_components_allowance':c.box(36.,11.5,24.,29.,23.,4.9)}
results={'PCB_plastic':[],'mechanical_pairs':[],'wire_plastic':[],'fastener_interference':[],'header_interference':[],'component_allowance_interference':[],'wire_active_ANT':[]}
def compare(name,a,b,out):
 for an,aa in a.items():
  for bn,bb in b.items():
   v=(aa.a^bb.a).volume()
   if v>1e-4:out.append([an,bn,round(v,6)])
compare('pcb',boards,solids,results['PCB_plastic'])
for i,(an,aa)in enumerate(solids.items()):
 for bn,bb in list(solids.items())[i+1:]:
  v=(aa.a^bb.a).volume()
  if v>1e-4:results['mechanical_pairs'].append([an,bn,round(v,6)])
compare('wire',c.wires,solids,results['wire_plastic'])
compare('fastener',fasteners,{**solids,**boards,**components},results['fastener_interference'])
compare('header',headers,solids,results['header_interference'])
compare('headerWire',headers,c.wires,results['header_interference'])
compare('component',components,solids,results['component_allowance_interference'])
act=c.P['esp_antenna'];ant=c.box(act[0],act[1],0,act[2]-act[0],act[3]-act[1],c.H)
for n,w in c.wires.items():
 v=(ant.a^w.a).volume()
 if v>1e-6:results['wire_active_ANT'].append([n,round(v,6)])
print('EXPANDED_CHECK',json.dumps(results,indent=2))
(c.R/'assembly-checks.json').write_text(json.dumps(dict(checks=results,nominal_pass=not any(results.values()),fastener_core_radius_note='Pilot threaded interfaces intentionally checked at0.85mm core. M2major1mm threads deliberately bite pre-tapped plastic.',factory_header_note='2.5mm plastic strip; PCBbottom5.5; tails modeled3.0mmunderPCB (bottom2.5). Trim only excess ends, retain factory spacers.',component_model_note='Engineering inset package allowances, not measured exact actual chip CAD.'),indent=2)+'\n')
if any(results.values()):raise RuntimeError('Expanded assembly verification failed')
# Fail-closed release combines all checks; prior drafts not accepted as final.
report=json.loads((c.R/'verification.json').read_text());report['expanded_assembly_checks']=results;report['all_nominal_checks_pass']=False;report['gaps_mm']['IMU_allowance_to_GPS_threaded_post']=1.2
report['RF_notes']=['No represented wire crosses activeESPantenna prismx4..12 or GPSselectedANTprism.','GPS/IMU own ESP-header stubs/spine atx19.7enter the15mm engineering exclusion; retained as explicit exception, reception needs physicaltest.','Allfastenersnylon; no metallic/signal/power additions in GPSANTselectedprism.']
(c.R/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
ff=[]
for i,(an,aa)in enumerate(fasteners.items()):
 for bn,bb in list(fasteners.items())[i+1:]:
  v=(aa.a^bb.a).volume()
  if v>1e-4:ff.append([an,bn,round(v,6)])
fw=[];compare('fastener_wire',fasteners,c.wires,fw)
print('FASTENER_PAIRS',ff,'FASTENER_WIRE',fw)
if ff or fw:raise RuntimeError('Fastener secondary check failed')
report=json.loads((c.R/'verification.json').read_text());report['fastener_pairs_interference']=ff;report['fastener_wire_interference']=fw
report['factory_header_model']={'plastic_thickness_mm':2.5,'tail_under_PCB_mm':3.0,'solder_tail_bottom_z_mm':2.5,'floor_clearance_mm':.7,'tail_note':'Trim excesssoldertails only, preservefactoryheaderplastic. Inspectallactualsolderjoints/IMUuprightheaders; IMU5mmoverallbudgetrequireslowprofiledirectsolder.'}
report['print_orientation']={'lid':'outer flat face down, locating skirt up; STL already rotated','power_cable_clamp_top':'outer flat face down, groove up; STL already rotated','other_parts':'flat minimum-Z base on bed; ESPrail lips/hoods small bridges need slicer preview'}
(c.R/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
# Hardware list is authoritative for assembly guide; all fasteners nylon recommended.
hw={
'case_outer_mm':[76,46,32.2],'case_height_excludes_powerlead_bend':True,
'fasteners':[{'part':'M2x3 pan head','quantity':4,'use':'ESPheader-supportrails','nuts':4}, {'part':'M2x12 pan head','quantity':4,'use':'IMUshoe tobodyraisednuts','nuts':4}, {'part':'M2x5 pan head','quantity':2,'use':'IMU2leftcornerLclamps, pre-tappedposts','nuts':0}, {'part':'M2x4 pan head','quantity':4,'use':'GPSPCB into2.4mm pre-tappedplasticposts','nuts':0}, {'part':'M2x5 countersunk','quantity':3,'use':'GPSframe into horizontal sidewall interface','nuts':0}, {'part':'M2x8 countersunk','quantity':3,'use':'lid','nuts':3}, {'part':'M2x8 pan head','quantity':2,'use':'powercable2-piececlamp','nuts':2}],
'M2_nuts_total':13,'fastener_material':'Nylonrecommendedall; mandatoryatRF/IMU/GPSpositions. No metalstandoff/screwintoantennaregions.',
'printed_parts':{'body':1,'lid':1,'esp38_datum_rail':1,'esp38_adjustable_rail':1,'imu_shoe_seller_38x36':'1ORreferenceprofile, neverboth','imu_shoe_reference_25_4x22_86':'alternativeonly','imu_corner_clamp_lower':1,'imu_corner_clamp_upper':1,'gps15733_three_point_frame':1,'power_cable_clamp_base':1,'power_cable_clamp_top':1,'distribution_locking_cover':1,'esp_edge_fit_coupon':'fitcheckfirst','m2_spacer_1mm':'optionalonly; changesstackheightneedsrecheck'},
'additional_parts':['USB-A5Vtwo-wirepowerlead3.5mmouterdiameter','14x7x1.6mmcutperfboard2isolated3V3/GNDrails','shortthinflexibleinsulatedsensorwires0.6mmODinunderheaderpowerchannel','heatshrinkandKaptoninsulation','M2tapforplasticpilotpostsbeforeelectronicsassembly'],
'print_instructions':{'material':'PETG prototype, ASA optional with suitable printer; avoid hot-car PLA','nozzle_mm':.4,'layer_mm':.2,'perimeters':4,'infill_percent':35,'GPS_frame':'Build-plate supports under raised frame bars/ears; lowest4postpads0.8mm below bars. Remove supports and pre-tapM2 before electronics.','lid':'STL alreadyflatoutsidefacebed/skirtup','power_cable_clamp_top':'STL alreadyflatoutsidefacebed/grooveup','thin_distribution_cover':'0.6mm=3layers at0.2; printsolid, inspectlatches','spacer':'Optionalspacer changesheight; do notaddblindly underGPS withoutrecheck'},
'assembly_order':['PrintfitcouponandsmallIMUshoeprofilesfirst; chooseprofilethatseatsactualPCBwithoutforcing.','Insert13nylonnutsintofloor/sidepocketswithpoweroff.','Build14x7mm3V3/GNDstarboard,inspectforshorts,insertretainingcover.','InstallESP38between2rails:antenna-leftUSB-right,headerspacersretained,tails<=3mmunderPCB, tighten4M2x3.','Routeunderheaderpairedpowerwiresthroughdesignated2.2mmwidechannel;tailsandinsulationmustnotrub.','Capture5VUSB-Acablein2-piececlampwith2M2x8;meter5V+polaritybeforeVIN/GNDsolder.','SoldercanonicalGPSI2CandIMUSPIshortwires,insulateandtieharnesstocarrier.','FixoneIMUshoe4M2x12;rigidIMUcornerseats+2M2x5Lclamps,opposite2moldedhoods.','MountGPSonframe4M2x4nylonscrewsintoself-prethreadedposts;framefixed3horizontalM2x5.','Continuity+shortcheckpoweredoff,thenpowerandBLE/IMU/GPSoutdoorfunctionalcheck.','Fitlid3M2x8;verifywireclearanceandnoforce.'],
'critical_assumptions':['ESP48.26x25.4ASINsellerdrawing, not60x32engineeringenvelope.','IMUexactASINseller38x36inconsistentwithheaderpitch; twoalternatefixedshoes—notassertionthatcloneismatchedAdafruit.','No actualprinting/fit/thermal/vibration/RFverification.','GPSframepostsunderside20.0mmvsIMUcomponentallowancetop18.8:minimum1.2mmnominalgapat4posts, inspectactualheights.','No simultaneousmain5VleadandMicroUSBservicepower.','Printedtappedpostsareprototypejoints, hand-tightonly; inspectbeforevehicleuse.']}
(c.R/'hardware-bom.json').write_text(json.dumps(hw,indent=2)+'\n')
# Alternative reference-size shoe validation. It is an XY alternative, not extra Z clearance.
smallsol={**solids,'imu_shoe_large':c.imu_small,'imu_corner_clamp_1':c.imu_clamp.shift(22,10.3,15.4),'imu_corner_clamp_2':c.imu_clamp_upper.shift(22,27.7,15.4)}
smallboards={**boards,'IMU_seller_envelope':c.box(27,10.3,13.8,22.86,25.4,1.6)}
smallwires={**c.wires,'IMU_SPI_bundle_left':c.tube([(22,34.43,8.5),(19.7,33,8.5),(19.7,23,8.5),(19.7,23,16.4),(28,23,16.4)],.85),'IMU_SPI_bundle_under':c.tube([(46,34.43,8.5),(47,37,10),(58,37,10),(64.8,39.8,10),(64.8,39.8,17.1),(48.59,39.8,17.1),(48.59,23,17.1)],.85)}
smallfast={n:q for n,q in fasteners.items()if not n.startswith('imu_clamp_screw_')}
for i,cy in enumerate([16.3,29.7]):smallfast[f'imu_clamp_screw_{i}']=c.cyl(23.5,cy,12,.85,5)+c.cyl(23.5,cy,17,1.8,1.4)
alt={'PCB_plastic':[],'wires_plastic':[],'fasteners_plastic_PCB':[]}
compare('alt',smallboards,smallsol,alt['PCB_plastic']);compare('alt',smallwires,smallsol,alt['wires_plastic']);compare('alt',smallfast,{**smallsol,**smallboards},alt['fasteners_plastic_PCB'])
print('REFERENCE_SHOE_CHECK',alt)
if any(alt.values()):raise RuntimeError('Alternative shoe failed')
report=json.loads((c.R/'verification.json').read_text());report['reference_shoe_checks']=alt;report['reference_shoe_routing_note']='Reference-size variant leftSPIfanout uses centerY23; rightSPIfanout ends atX48.59,Y23 rather than seller-size route. Terminal-specific wirefanout needs dryfit; no reusedassumedcloneholepattern.'
(c.R/'verification.json').write_text(json.dumps(report,indent=2)+'\n')

report=json.loads((c.R/'verification.json').read_text());report['all_nominal_checks_pass']=True
(c.R/'verification.json').write_text(json.dumps(report,indent=2)+'\n')
