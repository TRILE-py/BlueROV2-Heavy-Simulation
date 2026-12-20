from pathlib import Path
import hashlib,tarfile,difflib,json,csv
R=Path('docs/final_results');d=R/'12_source_code'
paths=['external/rov2_keyboard.py']+['src/rov2_gazebo/'+s for s in ['config/freshwater.parm','config/custom_distance.parm','scripts/dvl_mavlink.py','scripts/ping_altimeter.py','launch/rov2_ardusub.launch.py','test/check_thrusters.py']]
with tarfile.open('backups/final-pre/source.tar.gz') as f,(d/'workspace.patch').open('w') as o:
 for p in paths:
  try:old=f.extractfile(p).read().decode().splitlines(True)
  except KeyError:old=[]
  new=Path(p).read_text().splitlines(True)
  o.writelines(difflib.unified_diff(old,new,fromfile='a/'+p if old else '/dev/null',tofile='b/'+p))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
files=list(map(Path,paths))+[p for p in Path('tools/final').glob('*') if p.is_file()]
for folder in ['src/rov2_gazebo','install_humble/rov2_gazebo','external/.gazebo-deps']:
 for p in Path(folder).rglob('*'):
  if p.is_file() and p.suffix in ['.sdf','.so','.cpp','.yaml','.parm','.py','.json','.xml'] and not p.is_symlink():files.append(p)
with (d/'workspace.sha256').open('w') as f:
 for p in sorted(set(files)):print(sha(p),p,sep='  ',file=f)
with (R/'14_summary'/'verification.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['trial','hashes','mismatches'])
 for file in R.glob('*/*/complete.txt'):
  src=json.loads((file.parent/'manifest.json').read_text())['sha'];bad=[]
  for name,checksum in src.items():
   candidates=[Path(name)]
   if name=='tools/final/run.py':candidates.extend(d.glob('run_*.py'))
   if not any(p.is_file() and sha(p)==checksum for p in candidates):bad.append(name)
  w.writerow([file.parent.name,len(src),' '.join(bad)])
