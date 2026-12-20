"""Bundle report evidence without build trees, runtime files or binaries."""
from pathlib import Path
import csv,hashlib,zipfile,shutil
R=Path('docs/final_results')
def include(p):
 return (p.is_file() and not p.is_symlink() and not set(p.parts)&{'__pycache__','before','corrected','original','depth01'} and p.suffix.lower() not in ('.pyc','.bin','.so','.zip','.tlog') and not p.name.startswith('.~'))
files=[p for base in (R,Path('docs/final_audit'),Path('tools/final')) for p in base.rglob('*') if include(p)]
files+=list(map(Path,['docs/FINAL_PROGRESS.md','docs/SIM_TO_REAL.md','src/rov2_gazebo/models/bluerov2_heavy/model.sdf','src/rov2_gazebo/worlds/underwater.sdf','src/rov2_gazebo/launch/rov2_ardusub.launch.py','src/rov2_gazebo/test/check_thrusters.py','src/rov2_gazebo/scripts/ping_altimeter.py','src/rov2_gazebo/scripts/dvl_mavlink.py','external/rov2_keyboard.py']))
files+=list(Path('src/rov2_gazebo/config').glob('*.parm'))
index=R/'14_summary/files.csv';files=sorted(set(files)-{index})
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
with index.open('w') as f:
 w=csv.writer(f);w.writerow(['path','bytes','sha256'])
 for p in files:w.writerow([p,p.stat().st_size,sha(p)])
z=Path('docs/BLUEROV2_DO_AN_2_FINAL.zip')
with zipfile.ZipFile(z,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as dest:
 for p in files+[index]:dest.write(p)
with zipfile.ZipFile(z) as src:
 assert src.testzip() is None
 for p in files:assert hashlib.sha256(src.read(str(p))).hexdigest()==sha(p)
print(len(files)+1,z.stat().st_size,sha(z))
z.with_suffix('.zip.sha256').write_text(sha(z)+'  '+str(z)+'\n')
