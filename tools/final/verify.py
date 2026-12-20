from pathlib import Path
import zipfile,csv,subprocess as sp,re,xml.etree.ElementTree as ET
r=Path('docs/final_results')
for suffix in ('docx','pptx'):
 p=next(r.glob('*.'+suffix));z=zipfile.ZipFile(p);assert z.testzip() is None
 if suffix=='pptx':
  notes=[n for n in z.namelist() if re.match(r'ppt/notesSlides/notesSlide\d+.xml$',n)]
  assert len(notes)==35 and all(len(''.join(ET.fromstring(z.read(n)).itertext()))>40 for n in notes)
 pdf=p.with_suffix('.pdf');a=sp.check_output(['pdftotext','-layout',str(pdf),'-']).decode().rstrip().split('\f')
 print(p,len(a),'pages',min(len(s.strip()) for s in a),'minimum chars')
 if suffix=='pptx':
  assert len(a)==35
  for i,page in enumerate(a[1:],1):assert f'{i:02} / 34' in ' '.join(page.split()),i
 else:assert len(a)==40
with (r/'14_summary/verification.csv').open() as f:
 checks=list(csv.DictReader(f));assert all(not c['mismatches'] for c in checks)
 print(len(checks),'verified manifests')
with (r/'14_summary/runs.csv').open() as f:
 runs=list(csv.DictReader(f));assert len(runs)==len(checks)
 assert all(float(c['armed_end'])==0 for c in runs)
for p in r.glob('*.md'):
 for ref in re.findall(r'\]\(([^)]+)\)',p.read_text()):
  if not ref.startswith('http'):assert (p.parent/ref).is_file(),(p,ref)
