"""Read-only Blender 5.3.1 test. Run with factory defaults and disabled auto-execution."""
from pathlib import Path
from mathutils import Vector
import bpy, math, json, time
root=Path(__file__).resolve().parents[2]
def check(condition,what):
    if not condition:raise ValueError(what)
def load(file):
    bpy.ops.wm.open_mainfile(filepath=str(file),load_ui=False,use_scripts=False)
    s=bpy.context.scene
    check(s.camera is not None and s.camera.animation_data is not None,file.name)
    check(not bpy.utils.blend_paths(absolute=True,packed=False,local=False),file.name)
    check(len(bpy.data.libraries)==0 and s.rigidbody_world is None,file.name)
    check(not any(m.type in ('NODES','CLOTH','FLUID','DYNAMIC_PAINT','PARTICLE_SYSTEM') for o in s.objects for m in o.modifiers),file.name)
    check(s.render.fps/s.render.fps_base==60 and (s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage)==(1920,1080,100),file.name)
    check(s.render.image_settings.file_format=='PNG' and s.render.image_settings.color_depth=='16' and s.cycles.samples==16,file.name)
    return s
def extent(o,idx,low):
    return (min if low else max)((o.matrix_world @ Vector(v))[idx] for v in o.bound_box)
def first(s,name,point):
    origin=s.camera.matrix_world.translation
    direction=s.objects[name].matrix_world@Vector(point)-origin
    result=s.ray_cast(bpy.context.evaluated_depsgraph_get(),origin,direction.normalized(),distance=direction.length+.01)
    return result[4].name.split('.')[0] if result[0] else None
shots=[]
maximum=0.
nums={}
arrivals={}
tracking={}
last={}
samples=0
battery_gap=[]
boards=[]
static=[[] for i in range(4)]
visibility={}
for n,p in enumerate(sorted((root/'01_project').glob('S*.blend')),1):
    s=load(p);obs=s.objects
    check(s.frame_start==samples+1,p.name)
    check(s.render.filepath=='//../04_render/S%02d/AXIS_'%n,p.name)
    rig=next(o for o in s.objects if o.type=='ARMATURE')
    cams=[o for o in s.objects if o.type=='CAMERA']
    check(len(rig.pose.bones)==6 and len(cams)==1,p.name)
    check(not [m for m in bpy.data.meshes if not m.users],p.name)
    check(not [im for im in bpy.data.images if im.source in ('FILE','SEQUENCE','MOVIE','TILED')],p.name)
    check(not [v for v in bpy.data.fonts if v.filepath not in ('<builtin>','')],p.name)
    check(not [a for a in bpy.data.actions if not a.users],p.name)
    check(all(o.data.materials and all(m and m.node_tree for m in o.data.materials) for o in obs if o.type in ('MESH','CURVE')),p.name)
    terminals=[o for o in obs if o.name.startswith('Terminal')]
    pads=[o for o in obs if o.name.startswith('Power / contact')]
    stands=[o for o in obs if o.name.startswith('PCB support')]
    check(len(terminals)==len(pads)==20 and len(stands)==4,p.name)
    positions=set();lenses=[]
    for f in range(s.frame_start,s.frame_end+1):
        s.frame_set(f);samples+=1
        positions.add(tuple(s.camera.matrix_world.translation));lenses.append(s.camera.data.lens)
        base=obs['Flight body'].matrix_world.inverted()
        for i in range(4):
            hub=obs['Pitch / '+str(i)];motor=obs['Motor %02d'%(i+1)]
            delta=base @ hub.matrix_world.translation-base @ motor.matrix_world.translation
            maximum=max(maximum,math.hypot(delta.x,delta.y))
            if 1281<=f<=1321:static[i].append(hub.rotation_euler.z)
        if 1056<=f<=1356:
            vals={pb.name:pb.location.y for pb in rig.pose.bones}
            vals.update({'Lock'+str(j):obs['Thread / '+str(j)].location.z for j in range(4)})
            vals.update({'Latch'+str(j):obs['Latch slide '+str(j)].location.length for j in (-1,1)})
            vals['Bell']=obs['Bell rail / 0'].location.z
            if f==1056:tracking={k:[] for k in vals}
            for k,x in vals.items():
                tracking[k].append(abs(x))
                if abs(x)<.0000001 and abs(last.get(k,0))>.0000001:arrivals[k]=f
            last=vals
            if 1091<=f<=1180:
                gaps=[]
                for a in terminals:
                    b=min(pads,key=lambda o:(o.matrix_world.translation-a.matrix_world.translation).xy.length)
                    check((b.matrix_world.translation-a.matrix_world.translation).xy.length<1e-5,'contact alignment')
                    gaps.append(extent(a,2,True)-extent(b,2,False))
                battery_gap.append([f,min(gaps),max(gaps)])
                dz=[extent(obs['Flight PCB'],2,True)-extent(q,2,False) for q in stands]
                boards.append([f,min(dz),max(dz)])
            if f in (1114,1164,1171,1174):
                gauges=[first(s,'Rail / Battery',((j-1.5)*.116,-.895,2.051)) for j in range(4)]
                latches=[first(s,'Latch slide '+str(j),(j*.461,-.91,2.043)) for j in (-1,1)]
                chip=first(s,'Rail / Controller',(0,-.218,1.892))
                visibility[f]=dict(LEDs=gauges.count('Cell gauge'),release=latches.count('Release'),chip=chip)
        if f==1322:
            for i in range(4):check(abs(obs['Pitch / '+str(i)].rotation_euler.z-static[i][-1])>1e-5,'rotor start')
        if f%38==0:time.sleep(.20)
    check(len(positions)==s.frame_end-s.frame_start+1,'stationary camera')
    shots.append(dict(file=p.name,range=[s.frame_start,s.frame_end],camera=s.camera.name,camera_positions=len(positions),lens=[min(lenses),max(lenses)],rig_bones=6,objects=len(obs),materials=len(bpy.data.materials),external_media=0,external_libraries=0,physics_simulation=False))
    time.sleep(.37)
print('STOPS',arrivals,'PROXIES',visibility,flush=True)
check(len(shots)==13 and samples==1620,'timeline')
check(maximum<.00001,'motor axes')
check(max(max(slot)-min(slot) for slot in static)<1.e-6,'propeller drift before final lock')
check(all(abs(a-b)<1e-6 or a>b for tr in tracking.values() for a,b in zip(tr,tr[1:])),'return rail reversal')
for k,f in dict(Controller=1114,Battery=1164,Gimbal=1086,Bell=1206,Lid=1216,Motors=1239,Blades=1281,Lock0=1321,Latch1=1171).items():
    check(arrivals[k]==f,k)
check(arrivals['Latch-1']==1171 and all(arrivals['Lock'+str(j)]==1321-(j*5)//2 for j in range(4)),'latch timing')
for key,report,k in [('battery',battery_gap,1164),('PCB',boards,1114)]:
    check(all(min(row[1:])>-1e-5 and (max(row[1:])<1e-5 if row[0]>=k else min(row[1:])>1e-7) for row in report),key+' contact plane')
check(visibility[1114]['chip']=='Seal' and all(visibility[f]['LEDs']==4 and visibility[f]['release']==2 for f in [1164,1171]),'shot framing')
result=dict(blender=bpy.app.version_string,shots=shots,frames=samples,arrivals=arrivals,hub_motor_axis_checks=samples*4,maximum_lateral_axis_difference=maximum,propellers_stationary_after_seating=[1281,1321],rotor_start=1322,sample_rays=visibility,terminal_to_pad_z_range=battery_gap,pcb_to_standoffs_z_range=boards,units='Blender scene units. Checks apply only to listed locations and frames.')
print('AXIS_RESULT '+json.dumps(result,ensure_ascii=False),flush=True)
print('PASS',flush=True)
