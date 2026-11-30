from pathlib import Path
import argparse,hashlib,json,os,tempfile,zipfile
R=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--workspace',type=Path,required=True);args=parser.parse_args()
required=['READ_ME_FIRST_AR.html','BOM.csv','harness.csv','START_HERE.txt','sources.json','internal-harness-v2.json','harness-code-consistency.json','verification.json','assembly-checks.json','hardware-bom.json','MersadCustomV2.scad','build_v2.py','check_assembly.py','render_final.py','CAD_EDITING.md','parameters.json','requirements.txt']
for q in required:assert(R/q).is_file(),q
v=json.loads((R/'verification.json').read_text());assert v['all_nominal_checks_pass']
expect={q['part']+'.stl':q['sha256']for q in v['mesh_checks']}
assert len(expect)==14
assert{q.name for q in (R/'stl').glob('*.stl')}==set(expect)
for q,h in expect.items():assert hashlib.sha256((R/'stl'/q).read_bytes()).hexdigest()==h
allow=[]
for q in sorted(R.rglob('*')):
 if not q.is_file():continue
 rel=q.relative_to(R)
 if rel.parts[0]=='__pycache__'or q.suffix in('.brd','.zip','.tmp')or rel.name in('release-manifest.json','release-proof.json'):continue
 if rel.parts[0]=='preview'and q.suffix!='.png':continue
 allow.append(q)
entries=[dict(path=str(q.relative_to(R)),bytes=q.stat().st_size,sha256=hashlib.sha256(q.read_bytes()).hexdigest())for q in allow]
manifest={'release':'MERSAD_Custom_Enclosure_V2','outer_mm':[76,46,32.2],'status':'REFERENCE_DERIVED_VARIANT_TOLERANT_PHYSICAL_FIT_NOT_TESTED','stl_parts':14,'nominal_assembly_checks_pass':True,'files':entries}
(R/'release-manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');allow.append(R/'release-manifest.json')
out=R.parent/'deliverables'/'MERSAD_Custom_Enclosure_V2.zip';out.parent.mkdir(exist_ok=True)
fd,tmp=tempfile.mkstemp(prefix='.cad-v2-',suffix='.zip',dir=out.parent);os.close(fd)
try:
 with zipfile.ZipFile(tmp,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6)as z:
  for q in allow:z.write(q,'MERSAD_Custom_Enclosure_V2/'+str(q.relative_to(R)))
 with zipfile.ZipFile(tmp)as z:
  assert z.testzip()is None
  for e in entries:assert hashlib.sha256(z.read('MERSAD_Custom_Enclosure_V2/'+e['path'])).hexdigest()==e['sha256']
 os.replace(tmp,out)
finally:
 if os.path.exists(tmp):os.unlink(tmp)
# Atomic publication avoids cloud-placeholder truncation/write stalls.
def atomic(target,b):
 target.parent.mkdir(parents=True,exist_ok=True)
 fd,t=tempfile.mkstemp(prefix='.mersad-v2-',dir=target.parent)
 with os.fdopen(fd,'wb')as f:f.write(b)
 os.replace(t,target)
publish=args.workspace/'outputs'/'mersad_enclosure_v2'
for q in allow:atomic(publish/q.relative_to(R),q.read_bytes())
zip_workspace=args.workspace/'outputs'/'project_delivery'/out.name
atomic(zip_workspace,out.read_bytes())
proof={'zip':str(out),'workspace_zip':str(zip_workspace),'bytes':out.stat().st_size,'sha256':hashlib.sha256(out.read_bytes()).hexdigest(),'members':len(allow),'CRC_pass':True,'all_member_SHA_pass':True,'STL_count':14,'STL_hashes_match_verification':True,'workspace_file_hashes_match':all(hashlib.sha256((publish/q.relative_to(R)).read_bytes()).digest()==hashlib.sha256(q.read_bytes()).digest()for q in allow)}
(R/'release-proof.json').write_text(json.dumps(proof,indent=2)+'\n');atomic(publish/'release-proof.json',(R/'release-proof.json').read_bytes());print(json.dumps(proof,indent=2))
