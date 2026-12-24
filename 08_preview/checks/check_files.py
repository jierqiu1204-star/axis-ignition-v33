"""Verify the complete checkout with Python 3.9+ standard library, before editing."""
import csv,hashlib,json,struct,sys,time
from pathlib import Path as P
if not __debug__:raise SystemExit('Run Python with checks enabled')
root=P(__file__).resolve().parents[2]
sums=(root/'SHA256SUMS.txt').read_text(encoding='utf-8').splitlines()
inventory={s[66:]:s[:64] for s in sums}
assert len(sums)==len(inventory)
for i,(rel,digest) in enumerate(inventory.items()):
    f=root/rel
    assert root in f.resolve().parents and f.is_file() and not f.is_symlink(),rel
    h=hashlib.sha256()
    with f.open('rb') as inp:
        for block in iter(lambda:inp.read(1024*512),b''):h.update(block)
    assert h.hexdigest()==digest,rel
    if i%60==59:time.sleep(.15)
m=json.loads((root/'manifest.json').read_text(encoding='utf8'))
assert {e['path'] for e in m['files']}|{'manifest.json'}==set(inventory)
for e in m['files']:
    assert inventory[e['path']]==e['sha256'] and (root/e['path']).stat().st_size==e['bytes']
with (root/'shotlist.csv').open(encoding='utf-8-sig') as fh:
    rows=list(csv.DictReader(fh))
seq=[]
for row in rows:
    a,z=int(row['first']),int(row['last'])
    assert int(row['frames'])==z-a+1 and int(row['fps'])==60
    for i in range(a,z+1):
        rel=row['sequence']%i
        assert rel in inventory
        with (root/rel).open('rb') as h:b=h.read(26)
        assert b[:8]==b'\x89PNG\r\n\x1a\n' and struct.unpack('>IIBB',b[16:26])==(1920,1080,16,2)
        seq.append(i)
assert seq==list(range(1,1621)) and len(rows)==13
print('PASS',len(inventory),'SHA256',len(rows),'SHOTS',len(seq),'PNG16')
