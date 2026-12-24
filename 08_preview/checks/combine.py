"""Copy verified supplementary frame files into a local project. No network, no overwrite."""
from pathlib import Path
import hashlib,shutil,sys,time
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()
if len(sys.argv)!=2:raise SystemExit('Usage: python3 08_preview/checks/combine.py PATH_TO_PART_B')
root=Path(__file__).resolve().parents[2]
src=Path(sys.argv[1]).resolve()
lines=(root/'SHA256SUMS.txt').read_text(encoding='utf-8').splitlines()
tasks=[(line[:64],line[66:]) for line in lines if line[66:].startswith('04_render/S') and int(line[77:79])>=7]
if len(tasks)!=885:raise SystemExit('Incorrect supplementary inventory')
added=existing=0
for n,(expected,rel) in enumerate(tasks,1):
    a=src/rel;b=root/rel
    if src not in a.resolve().parents or root not in b.resolve().parents or a.is_symlink() or b.is_symlink():raise SystemExit('Unexpected link')
    if b.exists():
        if digest(b)!=expected:raise SystemExit('Existing file differs: '+rel)
        existing+=1
    else:
        if not a.is_file() or digest(a)!=expected:raise SystemExit('Missing or damaged: '+rel)
        b.parent.mkdir(parents=True,exist_ok=True)
        with a.open('rb') as f,b.open('xb') as g:shutil.copyfileobj(f,g,1024*1024)
        if digest(b)!=expected:raise SystemExit('Copy failed: '+rel)
        added+=1
    if n%48==0:time.sleep(.3)
print('PASS PART B',len(tasks),'CHECKED',added,'ADDED',existing,'ALREADY PRESENT')
