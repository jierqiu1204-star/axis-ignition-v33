"""Verify the bearing ledge on the editable assemblies and baked files. Read-only."""
import bpy, time, json, math
from pathlib import Path
root=Path(__file__).resolve().parents[2]
def inset(poly,p):
    return min(((v-u).x*(p-u).y-(v-u).y*(p-u).x)/(v-u).xy.length for u,v in zip(poly,poly[1:]+poly[:1]))
def check(dir):
    seated=opened=0;peak=peakxy=travelxy=0.;first=1;pos=1.e5;safe=1.e5;width=1.e5;sample={}
    for file in sorted((root/dir).glob('S*.blend')):
        bpy.ops.wm.open_mainfile(filepath=str(file),load_ui=False,use_scripts=False)
        s=bpy.context.scene;obs=s.objects
        assert s.frame_start==first and s.render.fps/s.render.fps_base==60
        rim=obs['Lid bearing rim'];lid=obs['Clamshell'];g=obs['Gasket']
        assert rim.parent==lid and lid.parent==obs['Rail / Lid'] and g.parent==obs['Airframe']
        assert not rim.hide_render and not any(o.modifiers or o.data.shape_keys for o in (lid,rim,g))
        assert len(rim.data.vertices)==288 and len(rim.data.polygons)==288 and len(g.data.vertices)==108
        assert all(not o.animation_data for o in (rim,g,lid))
        assert all(o.matrix_basis.is_identity for o in (rim,lid,g))
        seal=[v.co.copy() for v in g.data.vertices][-36:]
        outer=[v.co.copy() for v in lid.data.vertices][:36];inner=[v.co.copy() for v in lid.data.vertices][-36:]
        verts=[v.co.copy() for v in rim.data.vertices];bottom=verts[:72];top=verts[144:216]
        inside=min(inset(seal,v) for v in bottom)
        safe=min(safe,inside,min(inset(outer,v)for v in top),min(-inset(inner,v)for v in top))
        width=min(width,min((bottom[j]-bottom[j+36]).xy.length for j in range(36)))
        assert safe>.004 and width>.015
        assert all(abs(p.z-1.719)<1.e-6 for p in top+inner+outer)
        assert all(abs(p.z-1.707)<1.e-6 for p in bottom+seal)
        assert all(1.706999<=v.z<=1.719001 for v in verts)
        for f in range(s.frame_start,s.frame_end+1):
            s.frame_set(f);first=f+1
            ref=g.matrix_world.inverted()@rim.matrix_world
            delta=[(ref@v)-v for v in bottom]
            xy=max(q.xy.length for q in delta)
            lo=min(q.z for q in delta);hi=max(q.z for q in delta)
            assert lo>=-.000002,(file.name,f,xy,lo)
            if f<=453 or f>=1216:
                peakxy=max(peakxy,xy)
                assert xy<.000003,(file.name,f,xy,lo)
                assert max(abs(lo),abs(hi))<.000002,(f,lo,hi)
                peak=max(peak,abs(lo),abs(hi));seated+=1
            else:
                travelxy=max(travelxy,xy)
                assert lo>0,(f,lo);pos=min(pos,lo);opened+=1
            if f in (1,453,454,835,1215,1216,1321,1620):sample[f]=[lo,hi]
            if f%28==0:time.sleep(.18)
        print('SEAT',file.name,s.frame_start,s.frame_end,'OK',flush=True)
        time.sleep(.22)
    assert (first,seated,opened)==(1621,858,762)
    return dict(seated_frames=seated,open_frames=opened,land_points_per_frame=72,seated_max_abs_gap=peak,seated_max_xy_shift=peakxy,open_max_xy_travel=travelxy,min_unseated_gap=pos,sampled_land_width=width,edge_margin=safe,heights=[1.707,1.719],samples=sample)
if __name__=='__main__':
    data={d:check(d)for d in ('01_project','03_cache')}
    print('LID_DATA '+json.dumps(data))
    print('PASS LID',len(data)*1620*72,'contact samples')
