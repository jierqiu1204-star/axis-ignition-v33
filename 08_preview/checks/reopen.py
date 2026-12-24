"""Read-only Blender 5.3.1 validator. See the project README. No downloads or writes."""
from pathlib import Path as P
import bpy as b, csv, hashlib, json, time
import numpy as np
root=P(__file__).resolve().parents[2]
checks=root/'08_preview/checks'
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def safe(rel):
    p=(root/rel).resolve()
    assert root in p.parents and p.is_file(),rel
    return p
def load(path):
    assert b.ops.wm.open_mainfile(filepath=str(path),use_scripts=False,load_ui=False)=={'FINISHED'}
    s=b.context.scene
    assert not b.data.libraries and not b.utils.blend_paths(absolute=True,packed=False,local=False)
    assert (s.render.fps,s.render.fps_base,s.render.resolution_percentage)==(60,1,100)
    assert (s.render.resolution_x,s.render.resolution_y)==(1920,1080)
    assert s.camera and s.camera.animation_data and sum(o.type=='CAMERA' for o in s.objects)==1
    assert s.render.engine=='CYCLES' and s.cycles.samples==16
    assert s.render.image_settings.color_depth=='16' and not s.render.use_stamp_filename
    assert len(s.objects)==1223 and all(o.is_editable and not o.is_missing for o in s.objects)
    arm,=[ob for ob in s.objects if ob.type=='ARMATURE']
    assert not arm.hide_viewport and not arm.hide_select
    assert set(arm.pose.bones.keys())==set('Blades Gimbal Controller Battery Lid Motors'.split())
    assert all(o.data.materials and all(m and m.node_tree for m in o.data.materials) for o in s.objects if o.type in ('MESH','CURVE'))
    return s
def matrices(s):
    buf=np.empty(16*len(s.objects),np.float32)
    s.objects.foreach_get('matrix_world',buf)
    return buf.reshape(-1,16)
def detail_values(s):
    ca=s.camera.data
    a=[ca.lens,ca.shift_x,ca.shift_y,ca.dof.focus_distance,ca.dof.aperture_fstop]
    for mat in sorted(b.data.materials,key=lambda m:m.name):
        if mat.node_tree and mat.node_tree.nodes.get('Principled BSDF'):a.append(mat.node_tree.nodes['Principled BSDF'].inputs['Emission Strength'].default_value)
    a.extend(k.energy for k in sorted(b.data.lights,key=lambda m:m.name))
    for cu in sorted(b.data.curves,key=lambda m:m.name):a.extend([cu.bevel_factor_start,cu.bevel_factor_end])
    a.extend(k.key_blocks[-1].value for k in sorted(b.data.shape_keys,key=lambda m:m.name))
    for pb in next(o for o in s.objects if o.type=='ARMATURE').pose.bones:a.extend(list(pb.location))
    return np.array(a)
parts=['Airframe']+['Rail / '+k for k in ('Gimbal','Controller','Battery','Lid','Motors','Blades')]+['Lid bearing rim','Pitch / 0','Thread / 0','Flight body']
def flatten(m):return [v for row in m for v in row]
def end_pose(s):
    inv=s.objects['Flight body'].matrix_world.inverted()
    return {k:[flatten(s.objects[k].matrix_world),flatten(inv @ s.objects[k].matrix_world)] for k in parts}
with (root/'shotlist.csv').open(encoding='utf-8-sig') as h:
    shots=list(csv.DictReader(h))
assert len(shots)==13
ends={}; data=[];count=0
print('REOPEN Blender',b.app.version_string,flush=True)
for j,row in enumerate(shots,1):
    sid=row['id'];a,z=int(row['first']),int(row['last']);frames=range(a,z+1)
    assert sid=='S%02d'%j and a==count+1 and z>=a
    ref=json.loads((checks/(sid+'_bake.json')).read_text())
    src=safe(row['source']);cache=safe(row['cache'])
    assert digest(src)==ref['source_sha256'] and digest(cache)==ref['replay_sha256']
    s=load(src)
    assert s.name==row['scene'] and s.camera.name==row['camera'] and (s.frame_start,s.frame_end)==(a,z)
    assert s.render.filepath=='//../04_render/'+sid+'/AXIS_'
    names=[o.name for o in s.objects]
    world=[];aux=[]
    for f in frames:
        s.frame_set(f);world.append(matrices(s));aux.append(detail_values(s))
        if f in (1,1620):ends[f]=end_pose(s)
        if f%23==0:time.sleep(.25)
    time.sleep(.35)
    s=load(cache)
    assert (s.frame_start,s.frame_end)==(a,z) and not any(o.constraints for o in s.objects)
    ords={o.name:k for k,o in enumerate(s.objects)}
    order=[ords[n] for n in names]
    peak=extra=0.
    for k,f in enumerate(frames):
        s.frame_set(f)
        d=abs(world[k]-matrices(s)[order]);e=abs(aux[k]-detail_values(s))
        assert np.isfinite(d).all() and np.isfinite(e).all()
        peak=max(peak,float(d.max()));extra=max(extra,float(e.max()))
        if f%23==0:time.sleep(.25)
    total=len(names)*len(frames)
    assert total==ref['matrix_checks'] and peak<.00002 and extra<.00001,(sid,peak,extra)
    print('PAIR',sid,total,peak,extra,flush=True)
    data.append([sid,total,peak,extra]);count+=len(frames)
    del world,aux
    time.sleep(.55)
assert count==1620
summary={}
for name in parts:
    a,z=ends[1][name],ends[1620][name]
    result={'world_a':a[0],'world_z':z[0],'relative_a':a[1],'relative_z':z[1]}
    for i,k in enumerate(['world','relative']):
        result[k+'_max']=max(abs(u-v) for u,v in zip(a[i],z[i]))
    if name.startswith('Rail / ') or name in ('Lid bearing rim','Airframe'):
        assert result['relative_max']<.00001,name
    summary[name]=result
    print('ENDPOINT',name,result['world_max'],result['relative_max'],flush=True)
edit=safe(shots[0]['edit'])
assert b.ops.wm.open_mainfile(filepath=str(edit),load_ui=False,use_scripts=False)=={'FINISHED'}
s=b.context.scene
assert (s.frame_start,s.frame_end,s.render.fps,s.render.fps_base)==(1,1620,60,1)
seq=s.sequence_editor.strips
v=sorted((o for o in seq if o.type=='IMAGE'),key=lambda o:o.frame_final_start)
a=[o for o in seq if o.type=='SOUND']
assert len(v)==13 and len(a)==4
count=0
for row,x in zip(shots,v):
    assert x.directory.startswith('//') and x.channel==5
    assert (x.frame_final_start,x.frame_final_end)==(int(row['first']),int(row['last'])+1)
    base=P(b.path.abspath(x.directory)).resolve()
    assert base==(root/'04_render'/row['id']).resolve()
    for o in x.elements:
        count+=1
        assert base/o.filename==safe(row['sequence']%count)
assert count==1620
for t in a:
    p=P(b.path.abspath(t.sound.filepath)).resolve()
    assert t.sound.filepath.startswith('//') and p.is_file() and p.parent==(root/'06_audio').resolve()
    assert t.frame_final_start==1 and t.frame_final_end==1621 and not t.mute
assert {t.channel for t in a}=={1,2,3,4} and len({t.sound.filepath for t in a})==4
n=sum(x[1] for x in data)
stats=dict(series=data,checks=n,maxdiff=max(x[2] for x in data),maxaux=max(x[3] for x in data),edit_frames=count,edit_tracks=len(a))
print('END_JSON',json.dumps(summary))
print('PAIR_JSON',json.dumps(stats))
print('CONFORM',len(v),count,len(a))
print('PASS REOPEN',n,'MATRICES',stats['maxdiff'],'AUX',stats['maxaux'],flush=True)
