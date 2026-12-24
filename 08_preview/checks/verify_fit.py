"""Blender 5.3 read-only test. Inspect the two joint planes on all four rotor assemblies.
Start from a factory file with automatic execution disabled. No add-ons required.
"""
import bpy, math, time, json
from mathutils import Vector
from pathlib import Path
root=Path(__file__).resolve().parents[2]
def member(parent,name):
    a=[o for o in parent.children if o.name.split('.')[0]==name]
    assert len(a)==1,(name,len(a))
    return a[0]
def verts(obj):
    return [v.co for v in obj.data.vertices]
def minz(obj):return min(v.z for v in verts(obj))
def maxz(obj):return max(v.z for v in verts(obj))
def dia(obj,top):
    target=(maxz if top else minz)(obj)
    a=[math.hypot(v.x,v.y) for v in verts(obj) if abs(v.z-target)<1.e-6]
    return min(a),max(a)
def span(a,b):return min(a[1],b[1])-max(a[0],b[0])
def minrad(ob):return min(math.hypot(v.x,v.y) for v in verts(ob))
def pos(inv,ob,z):
    return inv@(ob.matrix_world@Vector((0,0,z)))
def zero():return dict(frames=0,max_seated_z=0,max_seated_xy=0,min_signed_axial_gap=1e6,min_open_gap=1e6,contact_radial_width=1e6)
def observe(v,p,q,seated,overlap,tag):
    dz=p.z-q.z
    dxy=math.hypot(p.x-q.x,p.y-q.y)
    v['min_signed_axial_gap']=min(v['min_signed_axial_gap'],dz)
    if seated:
        v['frames']+=1
        v['max_seated_z']=max(v['max_seated_z'],abs(dz))
        v['max_seated_xy']=max(v['max_seated_xy'],dxy)
        v['contact_radial_width']=min(v['contact_radial_width'],overlap)
        assert max(abs(dz),dxy)<2e-6 and overlap>.012,(tag,dz,dxy,overlap)
    else:
        v['min_open_gap']=min(v['min_open_gap'],dz)
    assert dz>-2e-6,(tag,dz)
    return dz
def columns(s,i):
    oo=s.objects
    hb=oo['Hub-'+str(i)]
    mo=oo['Motor %02d'%(i+1)]
    foot=oo['Motor foot / '+str(i+1)]
    peg=oo['Rotor socket / '+str(i+1)]
    sleeve=oo['Hub bushing / '+str(i+1)]
    ring=member(hb.parent,'Release collar')
    bolt=oo['Thread / '+str(i)]
    pin=member(bolt,'Threaded shaft')
    key=member(bolt,'Fastener thread')
    washer=member(bolt,'Collet stud')
    deck=oo['Airframe']
    candidates=[o for o in deck.children if o.name.startswith('Induction collar')]
    port=min(candidates,key=lambda o:math.hypot(o.location.x-mo.location.x,o.location.y-mo.location.y))
    # These are constant local coordinates on unmodified meshes.
    for o in (foot,peg,hb,port,pin,ring,sleeve,washer):
        assert not o.modifiers and not o.data.shape_keys and not o.animation_data and (o.scale-Vector((1,1,1))).length<1.e-6
    assert foot.parent==mo and peg.parent.parent==mo and hb.parent==bolt.parent
    w1=span(dia(hb,False),dia(peg,True))
    w2=span(dia(foot,False),dia(port,True))
    # Measure actual helical geometry and test its clearance in the narrowest bore.
    g=key.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh=g.to_mesh()
    thread=max(math.hypot(v.co.x,v.co.y) for v in mesh.vertices)
    g.to_mesh_clear()
    # The socket floor chamfer ends at 2.116. The tip cannot go below 2.121.
    aperture=min(minrad(ring),minrad(sleeve),minrad(hb),minrad(member(hb.parent,'Seat lip')),min(math.hypot(v.x,v.y) for v in verts(peg) if v.z>2.1155))
    radial=aperture*math.cos(math.pi/72)-thread
    assert radial>.001,(i,radial)
    floor=min(v.z for v in verts(peg) if math.hypot(v.x,v.y)<.040)
    assert abs(floor-2.115)<2e-6
    return (hb,minz(hb),peg,maxz(peg),foot,minz(foot),port,maxz(port),w1,w2,pin,minz(pin),floor,radial,washer,minz(washer),ring,maxz(ring))
total=0
r=[dict(hub=zero(),mount=zero(),min_socket_floor_clearance=1,min_bore_radial_clearance=1,max_pin_axis_offset=0,lock_contact_error=0) for i in range(4)]
snap={}
for path in sorted((root/'01_project').glob('S*.blend')):
    bpy.ops.wm.open_mainfile(filepath=str(path),load_ui=False,use_scripts=False)
    s=bpy.context.scene;s.frame_set(s.frame_start)
    assert s.render.fps==60 and s.frame_start==total+1
    geo=[columns(s,i) for i in range(4)]
    for f in range(s.frame_start,s.frame_end+1):
        s.frame_set(f)
        total+=1
        inv=s.objects['Flight body'].matrix_world.inverted()
        for i,values in enumerate(geo):
            hb,hz,peg,pz,foot,fz,port,tz,w1,w2,pin,z_pin,floor,radial,washer,zw,ring,zr=values
            v=r[i]
            a=pos(inv,hb,hz);b=pos(inv,peg,pz)
            c=pos(inv,foot,fz);d=pos(inv,port,tz)
            z1=observe(v['hub'],a,b,f<=258 or f>=1281,w1,('hub',i,f))
            z2=observe(v['mount'],c,d,f<=401 or f>=1239,w2,('mount',i,f))
            tip=pos(inv,pin,z_pin)
            bore=pos(inv,peg,floor)
            stop=tip.z-bore.z
            axis=(tip-bore).xy.length
            v['min_socket_floor_clearance']=min(v['min_socket_floor_clearance'],stop)
            v['max_pin_axis_offset']=max(v['max_pin_axis_offset'],axis)
            v['min_bore_radial_clearance']=min(v['min_bore_radial_clearance'],radial-axis)
            assert stop>.006 and axis<2.e-6 and radial-axis>.001,(i,f,stop,axis)
            clamp=pos(inv,washer,zw).z-pos(inv,ring,zr).z
            assert clamp>-2e-6,(i,f,clamp)
            if f>=1321 or f<=193:
                assert abs(clamp)<2.e-6 and .027<b.z-tip.z<.028,(i,f,clamp)
                v['lock_contact_error']=max(v['lock_contact_error'],abs(clamp))
            if f in (1,181,1239,1281,1321,1431,1620):
                snap.setdefault(str(f),[]).append(dict(station=i+1,hub=z1,mount=z2,pin_depth=b.z-tip.z,clamp=clamp))
        if f%36==0:time.sleep(.24)
    time.sleep(.45)
    print('FIT',path.name,total,flush=True)
assert total==1620
print('MEASURE '+json.dumps(dict(frames=total,stations=4,interface_checks=total*8,tolerance=2e-6,units='Blender scene units, axial distance positive when separated',expected_contact_frames=dict(hub=[[1,258],[1281,1620]],mount=[[1,401],[1239,1620]]),stations_data=r,samples=snap)),flush=True)
print('FIT PASS')
