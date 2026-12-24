"""Read-only per-frame hub centering and cover measurements. Use Blender 5.3.1."""
from pathlib import Path
import bpy,sys,math,csv,time
here=Path(__file__).resolve().parent
root=here.parents[1]
cols=['group','shot','frame','seated','lid_min_z','lid_max_z']+[f'{kind}_{i}'for i in range(1,5) for kind in ('dx','dy','radius')]
def measures():
    for directory in ('01_project','03_cache'):
        files=sorted((root/directory).glob('S*.blend'))
        assert len(files)==13
        counter=0
        for file in files:
            assert bpy.ops.wm.open_mainfile(filepath=str(file),use_scripts=False,load_ui=False)=={'FINISHED'}
            s=bpy.context.scene;obs=s.objects
            rim=obs['Lid bearing rim'];g=obs['Gasket']
            land=[v.co.copy()for v in rim.data.vertices][:72]
            assert len(land)==72 and all(abs(v.z-1.707)<1.e-6 for v in land)
            for f in range(s.frame_start,s.frame_end+1):
                s.frame_set(f);counter+=1;assert f==counter
                body=obs['Flight body'].matrix_world.inverted()
                transform=g.matrix_world.inverted() @ rim.matrix_world
                gap=[(transform @ v).z-v.z for v in land]
                closed=f<=453 or f>=1216
                if closed: assert max(map(abs,gap))<2.e-6
                else: assert min(gap)>0
                row=[directory,file.name[:3],f,int(closed),min(gap),max(gap)]
                for i in range(4):
                    u=body @ obs['Pitch / '+str(i)].matrix_world.translation
                    v=body @ obs['Motor %02d'%(i+1)].matrix_world.translation
                    d=u-v;r=math.hypot(d.x,d.y)
                    assert math.isfinite(r) and r<1.e-5
                    row.extend([d.x,d.y,r])
                yield row
                if f%24==0:time.sleep(.20)
            time.sleep(.35)
        assert counter==1620
target=here/'axes.csv'
export='--rows' in sys.argv
if not export:
    with target.open(encoding='utf-8-sig',newline='') as stream:
        reader=csv.reader(stream)
        assert next(reader)==cols
        old=list(reader)
    assert len(old)==3240
else:print('MEAS,'+','.join(cols),flush=True)
peaks={'01_project':0.,'03_cache':0.};error=0.
for count,rec in enumerate(measures(),1):
    peaks[rec[0]]=max(peaks[rec[0]],*rec[8::3])
    if export:print('MEAS,'+','.join(map(str,rec)),flush=True)
    else:
        row=old[count-1]
        assert len(row)==len(rec) and row[:4]==list(map(str,rec[:4]))
        for u,v in zip(row[4:],rec[4:]):
            assert math.isfinite(float(u)) and math.isfinite(v)
            error=max(error,abs(float(u)-v))
assert count==3240 and error<2.e-6
print('AXES',count,'ROWS',count*4,'AXES',peaks['01_project'],peaks['03_cache'],flush=True)
if not export:print('PASS TABLE max_abs_delta',error,flush=True)
