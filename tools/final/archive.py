"""Save BIN logs from own isolated workspaces, extract selected records."""
from pathlib import Path
import csv,json,shutil
from pymavlink import mavutil
out=Path('backups/final-logs');out.mkdir(exist_ok=True)
for marker in Path('docs/final_results').glob('*/*/complete.txt'):
 p=marker.parent
 ws=Path(json.loads((p/'manifest.json').read_text())['ws'])
 dest=out/(p.name+'.BIN')
 if not dest.exists():
  paths=list(ws.glob('external/sitl-run/*/logs/*.BIN'))
  if not paths:continue
  shutil.copyfile(max(paths,key=lambda f:f.stat().st_size),dest)
 if (p/'ATT.csv').exists():continue
 m=mavutil.mavlink_connection(str(dest));writers={};files=[]
 while True:
  a=m.recv_match()
  if not a:break
  k=a.get_type()
  if k not in ['ATT','PHDS','PSCD','MODE']:continue
  d=a.to_dict()
  if k not in writers:
   file=(p/(k+'.csv')).open('w');files.append(file)
   writers[k]=csv.DictWriter(file,list(d));writers[k].writeheader()
  writers[k].writerow(d)
 for file in files:file.close()
 print(p.name,list(writers))
