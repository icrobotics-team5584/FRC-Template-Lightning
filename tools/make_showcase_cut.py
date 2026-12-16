from pathlib import Path
import json,struct,hashlib,copy,zipfile
base=Path('FieldSimLogs')
dest=base/'RebuiltDirector'
dest.mkdir(exist_ok=True)
release=Path('build/test-results/wpilibUserProgramCatch2Test/windowsx86-64/release')
def read(path):
    raw=path.read_bytes()
    assert raw[:8]==b'WPILOG\x00\x01'
    i=12+int.from_bytes(raw[8:12],'little')
    fields={}
    starts={}
    rows={}
    while i<len(raw):
        h=raw[i];i+=1
        def take(n):
            nonlocal i
            i+=n
            return int.from_bytes(raw[i-n:i],'little')
        entry=take(1+(h&3))
        size=take(1+((h>>2)&3))
        time=take(1+(h>>4))
        data=raw[i:i+size];i+=size
        assert len(data)==size
        if not entry:
            if data[0]==0:
                k,n=struct.unpack_from('<II',data,1)
                key=data[9:9+n].decode().split('/')[-1]
                fields[k]=key
                starts[key]=data
                rows[key]={}
        else:rows[fields[entry]][time]=data
    return starts,rows

src=base/'Rebuilt2026.wpilog'
repeat=release/src.name
assert src.read_bytes()==repeat.read_bytes()
main,first=read(src)
other,contact=read(release/'RebuiltMidfieldContact.wpilog')
_,trench=read(release/'RebuiltTrench.wpilog')
_,rollback=read(release/'RebuiltRollback.wpilog')
_,intake=read(release/'RebuiltIntake.wpilog')
for recording in (first, contact, trench, rollback, intake):
    for field, capacity in (('Inventory', 40), ('NorthInventory', 12)):
        assert all(0 <= int.from_bytes(value, 'little', signed=True) <= capacity
                   for value in recording.get(field, {}).values()), f'{field} exceeds hopper capacity'
import math
rollback['HeightM']={}
rollback['PitchDeg']={}
for t,p in rollback['Bessie'].items():
    _,_,z,w,x,y,qz=struct.unpack('<7d',p)
    rollback['HeightM'][t]=struct.pack('<d',z)
    rollback['PitchDeg'][t]=struct.pack('<d',math.degrees(math.asin(max(-1,min(1,2*(w*y-qz*x))))))
assert int.from_bytes(intake['Inventory'][199*20000],'little')==40
depot_start=4500
depot_full=next(t//20000 for t,v in first['RedDepotReady'].items() if v!=b'\x00')
red_depot_load=int.from_bytes(first['Inventory'][depot_full*20000],'little')
depot_empty=next(t//20000 for t,v in first['Inventory'].items() if t>depot_full*20000 and int.from_bytes(v,'little')==0)
depot_end=5*math.ceil((depot_empty+60)/5)
red_take_seconds=(depot_end-depot_start)*.02
red_pullback=(depot_full-depot_start)*.02
assert int.from_bytes(first['BessieShots'][depot_end*20000],'little')-int.from_bytes(first['BessieShots'][depot_full*20000],'little')==red_depot_load
kit_start=4750
kit_ready=next(t//20000 for t,v in first['NorthDepotReady'].items() if v!=b'\x00')
kit_empty=next(t//20000 for t,v in first['NorthInventory'].items() if t>kit_ready*20000 and int.from_bytes(v,'little')==0)
kit_end=5*math.ceil((kit_empty+60)/5)
kit_last_zero=max(t for t,v in first['NorthInventory'].items()
                  if kit_start*20000<=t<=kit_ready*20000 and int.from_bytes(v,'little')==0)
kit_first_capture=next(t//20000 for t,v in first['NorthInventory'].items()
                       if t>kit_last_zero and int.from_bytes(v,'little')>0)
kit_base_shots=int.from_bytes(first['NorthShots'][kit_ready*20000],'little')
kit_shot=next(t//20000 for t,v in first['NorthShots'].items()
             if t>kit_ready*20000 and int.from_bytes(v,'little')>kit_base_shots)
kit_clip_start=max(kit_start,kit_first_capture-50)
kit_shoot_start=kit_shot-5
kit_pickup_seconds=(kit_ready-kit_clip_start)*.02
kit_shoot_seconds=(kit_end-kit_shoot_start)*.02
kit_retreat_seconds=7-kit_pickup_seconds-kit_shoot_seconds
assert kit_retreat_seconds>0
kit_parts=[(kit_pickup_seconds,kit_clip_start,kit_ready),
           (kit_retreat_seconds,kit_ready,kit_shoot_start),
           (kit_shoot_seconds,kit_shoot_start,kit_end)]
trench_start,trench_end=35,160
# Landing is not the end of motion: hub returns continue rolling on the carpet.
last_motion=kit_end
previous=None
for t,raw in first['Fuel'].items():
    if t<kit_end*20000:continue
    ids=[value[0] for value in struct.iter_unpack('<q',first['FuelIds'][t])]
    # Fuel is spherical: track resting positions rather than residual spin.
    poses=dict(zip(ids,(pose[:3] for pose in struct.iter_unpack('<7d',raw))))
    if previous is not None and poses!=previous:last_motion=t//20000
    previous=poses
final_end=max(kit_end+150,5*math.ceil((last_motion+151)/5))
assert final_end*20000<=max(first['Fuel']), 'Source recording needs more time for Fuel to settle.'
fresh_bursts=[t//20000 for t,v in first['FreshBurstShot'].items() if v!=b'\x00']
volley=fresh_bursts[0]
volley_end=next(t//20000 for t,v in first['Inventory'].items() if t>volley*20000 and int.from_bytes(v,'little')==0)
volley_tail=(volley_end+60-volley-43)*.02
volley_seconds=4+volley_tail
peak_shot=max(first['ShotAimError'],key=lambda t:abs(struct.unpack('<d',first['ShotAimError'][t])[0]))//20000
flight=max(t for t in fresh_bursts if t<=peak_shot)
previous=0
blue_fire=None
for t,v in first['NorthShots'].items():
    shots=int.from_bytes(v,'little')
    if shots>previous and t>40000000:
        blue_fire=t//20000;break
    previous=shots
assert blue_fire is not None
blue_start=blue_fire-100
# Each segment defines its output duration and the range of recorded 20 ms frames.
cuts=[
 ('01 Volley','Arc',first,[(2,volley-10,volley+43),(2,volley+43,volley+43),(volley_tail,volley+43,volley_end+60)],'Bessie  •  Team 5584'),
 ('02 Rush','Wide',first,[(5,0,250)],'408 midfield Fuel. 24 in each depot.'),
 ('04 Contact','Contact',contact,[(16,0,800)],'Opposing robots and loose Fuel exchange contact forces.'),
 ('04b Trench','Trench',trench,[(2.5,trench_start,trench_end)],'Bessie passes under the trench.'),
 ('06 Flight','Hub',first,[(1,flight,flight+50),(2,flight+50,flight+50),(3,flight+50,flight+200)],'Follow the arc into the red hub.'),
 ('08 Blue hub','Blue hub',first,[(4.5,blue_start,blue_start+225)],'Blue KitBots keep the cycle moving.'),
 ('09 Red depot','Red depot',first,[(red_take_seconds,depot_start,depot_end)],'Bessie: collect, retreat, shoot.'),
 ('10 Blue depot','Blue depot',first,kit_parts,'KitBot collects a partial load; the remaining Fuel stays.'),
 ('11 Finale','Wide',first,[((final_end-kit_end)*.02,kit_end,final_end)],'Thanks to Team 4414 for the OpenAI credits.')
]
cameras={
 'Wide':([.06,11.27,7.63],[0,.5,0]),
 'Arc':([6.3,3.5,5.7],[4.9,1.45,.9]),
 'Ramp':([2.13,1.45,3.2345],[3.03,.25,1.5745]),
 'Contact':([1.03,5.,4.8345],[.03,.5,.2345]),
 'Intake':([1.25,3.2,3.35],[1.12,.25,1.5]),
 'Hub':([2.7,3.85,4.35],[4.45,1.5,.58]),
 'Blue hub':([-3.27,6,-4.97],[-3.47,.5,-.77]),
 'Red depot':([6.7,1.5,3.5],[7.6,.2,1.93]),
 'Blue depot':([-6.7,1.5,-3.5],[-7.6,.2,-1.93]),
 'Overhead':([0,12,.12],[0,.1,0]),
 'Trench':([.13,.43,2.9345],[3.73,.28,3.3845])}
layout=json.loads(Path('docs/Rebuilt2026.json').read_text())
layout['hubs'][0]['state']['sidebar']={'width':320,'expanded':['/Playback']}
tabs=layout['hubs'][0]['state']['tabs']['tabs']
for tab in tabs:
    sources=(tab.get('controller') or {}).get('sources',[])
    for i,source in enumerate(sources):
        if source.get('logKey')=='/Rebuilt/Bessie' and not any(x.get('logKey')=='/Rebuilt/BessieTurret' for x in sources):
            sources.insert(i+1,dict(type='component',logKey='/Rebuilt/BessieTurret',logType='Pose3d[]',visible=True,options={}))
            break
views=[]
for title,(position,target) in cameras.items():
    view=copy.deepcopy(tabs[1])
    view.update(title=title,controlsHeight=0,controllerUUID=hashlib.md5(title.encode()).hexdigest())
    view['renderer'].update(cameraPosition=position,cameraTarget=target)
    views.append(view)
import math
# World coordinates in metres. Each shot moves from the first eye point to the second.
shots = {
    'Arc': ((15.3, -1.5, 2.5), (9.8, 1.1, .75), (12.6, 3.0, 1.1)),
    'Wide': ((8.27, -3.2, 9.4), (8.27, -2.4, 8.6), (8.27, 4, .45)),
    'Ramp': ((10.4, .8, 1.45), (10.0, .8, 1.45), (11.3, 2.46, .25)),
    'Contact': ((9.3,-.8,5.),(8.3,-.3,4.7),(8.3,3.8,.5)),
    'Intake': ((10.1, .8, 2.4), (9.1, .85, 2.25), (9.6, 2.46, .2)),
    'Hub': ((15.4, .35, 3.25), (12.1, .25, 3.45), (13.12, 3.15, 1.47)),
    'Blue hub': ((5.,9.,6.),(2.2,7.7,3.),(4.8,4.8,.5)),
    'Red depot': ((13.8,.1,1.5),(14.9,.55,1.05),(15.95,2.1041,.2)),
    'Blue depot': ((2.8,8.,1.5),(1.6,7.3,1.1),(.59,5.9649,.2)),
    'Trench': ((8.4,1.1,.43),(8.1,1.1,.43),(12.,.65,.28)),
    'Overhead': ((8.27, 3.9, 8.8), (8.27, 3.9, 7.3), (8.27, 4, 0))
}

contact_a=struct.unpack('<7d',contact['Bessie'][0])
contact_b=struct.unpack('<7d',contact['KitBots'][0])
contact_x=(contact_a[0]+contact_b[0])/2
contact_y=(contact_a[1]+contact_b[1])/2
shots['Contact']=((contact_x+.8,contact_y-4.7,4.5),(contact_x-.2,contact_y-4.3,4.2),(contact_x,contact_y,.5))

def camera_pose(angle, u):
    start, end, focus = shots[angle]
    if angle=='Intake':
        pose=struct.unpack('<7d',smooth(intake,'Bessie',min(149,u*150)))
        start=end=(pose[0]+2.5,pose[1]+.8,2.8)
        focus=(pose[0],pose[1]-.6,.2)
    if angle=='Trench':
        pose=struct.unpack('<7d',smooth(trench,'Bessie',trench_start+u*(trench_end-trench_start)))
        start=end=(pose[0]-2.6,pose[1]+.2+.08*math.sin(math.pi*u),.43)
        focus=(pose[0],pose[1],.28)
    if angle=='Blue depot':
        remaining=7*u
        frame=kit_end
        for seconds,a,b in kit_parts:
            if remaining<=seconds:
                frame=a+(b-a)*remaining/seconds
                break
            remaining-=seconds
        pose=struct.unpack('<7d',smooth(first,'KitBots',frame)[:56])
        widen=min(1,max(0,(7*u-kit_pickup_seconds)/1.2))
        widen=widen*widen*(3-2*widen)
        start=end=(pose[0]+.7-4.5*widen,pose[1]+1.8+widen,2.4+.9*widen)
        focus=(pose[0]-.15+.65*widen,pose[1],.3+.6*widen)
    if angle=='Contact':
        frame=min(799,u*800)
        red_pose=struct.unpack('<7d',smooth(contact,'Bessie',frame))
        blue_pose=struct.unpack('<7d',smooth(contact,'KitBots',frame))
        mx=(red_pose[0]+blue_pose[0])/2;my=(red_pose[1]+blue_pose[1])/2
        spread=math.hypot(red_pose[0]-blue_pose[0],red_pose[1]-blue_pose[1])
        start=end=(mx+.4,my-max(2.7,spread*1.05),max(2.7,spread*.75))
        focus=(mx,my,.3)
    if angle=='Arc':
        seconds=volley_seconds*u
        if seconds<2:
            start,end,focus=(15.3,-1.5,2.5),(14.3,-1.1,2.3),(13.4,3,.9)
            u=seconds/2
        else:
            start,end=(14.3,-1.1,2.3),(9.8,1.1,.75)
            u=min(1,(seconds-2)/2)
            ease=u*u*(3-2*u)
            focus=tuple(a+(b-a)*ease for a,b in zip((13.4,3,.9),(12.6,3,1.1)))
    if angle == 'Hub':
        # Move around the frozen volley between 50 and 53 seconds.
        u = min(1, max(0, (4.5*u-1)/2))
    if angle == 'Red depot':
        seconds=red_take_seconds*u
        if seconds<red_pullback:
            u=seconds/red_pullback
        else:
            start,end=(14.9,.55,1.05),(16.2,-2.,4.5)
            u=min(1,seconds-red_pullback)
            ease=u*u*(3-2*u)
            focus=tuple(a+(b-a)*ease for a,b in zip((15.95,2.1041,.2),(13.3,3.,.6)))
    u = u*u*(3-2*u)
    eye = [a+(b-a)*u for a,b in zip(start,end)]
    x,y,z = [a-b for a,b in zip(focus,eye)]
    yaw = math.atan2(y,x)/2
    pitch = math.atan2(-z,math.hypot(x,y))/2
    cy,sy,cp,sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return struct.pack('<7d', *eye, cy*cp, -sy*sp, cy*sp, sy*cp)

for view in views:
    for source in view['controller']['sources']:
        if source.get('options',{}).get('model')=='Bessie 2026 (5584)':source['options']['model']='Bessie 2026 Red (5584)'
auto=copy.deepcopy(views[0])
auto.update(title='Play',controllerUUID='a721e1a87b66484cb5081ecfd0f391dc')
# A fixed camera mounted on the recorded pose follows the same timeline as the robots.
auto['controller']['sources'].insert(0,dict(type='robot',logKey='/Director/View',logType='Pose3d',visible=True,options={'model':'5584 Director'}))
auto['renderer']['cameraIndex']=0
tabs[1:2]=[auto,*views]

(dest/'Cameras.json').write_text(json.dumps(layout,indent=2))
def blend_pose(a,b,u):
    pos=[x+(y-x)*u for x,y in zip(a[:3],b[:3])]
    q=list(b[3:])
    if sum(x*y for x,y in zip(a[3:],q))<0:q=[-x for x in q]
    q=[x+(y-x)*u for x,y in zip(a[3:],q)]
    length=sum(v*v for v in q)**.5
    return struct.pack('<7d',*pos,*[v/length for v in q])

def smooth(source,name,frame):
    a=int(frame);u=frame-a;b=a+1
    raw=source[name].get(a*20000,b'')
    if name not in ('Bessie','BessieTurret','KitBots','Fuel','FuelIds') or u<1e-8:return raw
    end=source[name].get(b*20000,raw)
    if name in ('Fuel','FuelIds'):
        ids=[x[0] for x in struct.iter_unpack('<q',source['FuelIds'][a*20000])]
        next_ids=[x[0] for x in struct.iter_unpack('<q',source['FuelIds'].get(b*20000,source['FuelIds'][a*20000]))]
        if name=='FuelIds':
            return b''.join(struct.pack('<q',i)for i in ids if i in next_ids)
        first=list(struct.iter_unpack('<7d',raw));last=list(struct.iter_unpack('<7d',end))
        assert len(ids)==len(first) and len(next_ids)==len(last)
        matches=dict(zip(next_ids,last))
        return b''.join(blend_pose(p,matches[i],u)for i,p in zip(ids,first)if i in matches)
    first=list(struct.iter_unpack('<7d',raw));last=list(struct.iter_unpack('<7d',end))
    return b''.join(blend_pose(x,y,u)for x,y in zip(first,last))

def playback_cue(title, seconds, first, last, elapsed):
    speed=abs(last-first)*.02/seconds
    mode='PAUSED' if first==last else 'SLOW MO' if speed<.98 else 'FAST' if speed>1.02 else 'REAL TIME'
    feature={'01 Volley':'Shot arc','02 Rush':'Shared world','03 Ramp':'Rollback',
             '04 Contact':'Midfield contact','04b Trench':'Trench','05 Pickup':'Intake','06 Flight':'Trajectory',
             '07 Traffic':'Fuel traffic','08 Blue hub':'Blue alliance','09 Red depot':'Red depot',
             '10 Blue depot':'Blue depot','11 Finale':'Finale'}[title]
    return {'Feature':feature, 'Mode':mode, 'Speed':('1x' if abs(speed-1)<1e-8 else f'{speed:.2f}x'),
            'Resume':f'in {max(0,seconds-elapsed):.1f}s' if mode=='PAUSED' else '-'}

def write(path,sequence):
    with path.open('wb') as f:
        f.write(b'WPILOG\x00\x01'+bytes(4))
        def emit(k,t,b):
            f.write(struct.pack('<BIIQ',127,k,len(b),t))
            f.write(b)
        ids={}
        for name,start in list(main.items())+[('KitSpeed',other['KitSpeed'])]:
            if name in ['Event','Scenario']:continue
            k=ids[name]=len(ids)+1
            emit(0,0,b'\0'+struct.pack('<I',k)+start[5:])
            if name.startswith('struct:'):emit(k,0,next(iter(first[name].values())))
        for name in ['Shot','Camera']:
            k=ids[name]=len(ids)+1
            raw=('/Director/'+name).encode()
            emit(0,0,struct.pack('<BII',0,k,len(raw))+raw+struct.pack('<I',6)+b'string'+bytes(4))
        for name in ('Feature','Mode','Speed','Resume'):
            key='Playback'+name
            ids[key]=len(ids)+1
            raw=('/Playback/'+name).encode()
            emit(0,0,struct.pack('<BII',0,ids[key],len(raw))+raw+struct.pack('<I',6)+b'string'+bytes(4))
        view_id=len(ids)+1
        view_name=b'/Director/View'
        kind=b'struct:Pose3d'
        emit(0,0,struct.pack('<BII',0,view_id,len(view_name))+view_name+struct.pack('<I',len(kind))+kind+bytes(4))
        t=0
        output_frame=0
        for title,angle,source,parts,_ in sequence:
            emit(ids['Shot'],t,title.encode());emit(ids['Camera'],t,angle.encode())
            start_time=t
            duration=sum(part[0] for part in parts)*1000000
            previous=None
            for seconds,a,b in parts:
                for j in range(round(seconds*60)):
                    frame=a+j*(b-a)/round(seconds*60)
                    if j%6==0:
                        for name,value in playback_cue(title,seconds,a,b,j/60).items():
                            emit(ids['Playback'+name],t,value.encode())
                    emit(view_id,t,camera_pose(angle,(t-start_time)/duration))
                    if frame!=previous:
                        for name,k in ids.items():
                            if name in ('Shot','Camera') or name.startswith(('struct:','Playback')):continue
                            data=smooth(source,name,frame) if name in source else (b'' if name in ('Fuel','KitBots','FuelIds','BessieTurret') else bytes(8))
                            emit(k,t,data)
                        previous=frame
                    output_frame+=1
                    t=round(output_frame*1000000/60)
        emit(ids['Shot'],t,title.encode())
        if title=='11 Finale':
            emit(ids['PlaybackMode'],t,b'COMPLETE')
            emit(ids['PlaybackSpeed'],t,b'0x')
            emit(ids['PlaybackResume'],t,b'-')
    _,check=read(path)
    assert max(check['Shot'])==t
    assert all(len(b)==56 for b in check['Bessie'].values())
    assert all(len(b)%56==0 for b in check['Fuel'].values())
    return t

director_duration=write(dest/'Director.wpilog',cuts)/1000000
assert 60<=director_duration<=90
def stamp(t):
    ms=round(t*1000)
    return f'{ms//3600000:02d}:{ms//60000%60:02d}:{ms//1000%60:02d},{ms%1000:03d}'
subs=[]
guide=['# REBUILT 2026 | Team 5584','',
'Copy Robot_5584Director and Robot_Bessie2026Red into the AdvantageScope user assets folder and restart the viewer. Import Cameras.json in AdvantageScope 2026 and load Director.wpilog. Use 1× playback. The timing includes slow motion, acceleration and held frames. Select Play for automatic cuts and camera motion. Wide stays fixed. The Playback sidebar labels deliberate freezes and shows a resume countdown and recorded speed. To film, load each numbered take with the matching camera tab, select the beginning and wait for the Fuel mesh to appear. Record the 3D viewport only. Import Captions.srt over the assembled showcase.','',
'The midfield contact and trench takes are separate from the three-robot run. The contact drivers compete for Fuel, recover after impact and keep driving. The hub count includes both sides.','',
'| Time | Take | View | Capture cue |','|---|---|---|---|']
notes={
 '01 Volley':'Start on the first volley. Cut on the first held arc.',
 '02 Rush':'Show the untouched midfield and depot piles.',
 '04 Contact':'Show the contest continuously at 1x, including both return and shooting cycles.',
 '04b Trench':'A 2.5-second moving close-up of Bessie curving under the trench.',
 '06 Flight':'Move around the held trajectory, then resume into the red hub.',
 '08 Blue hub':'Follow the blue KitBot cycle from a fresh camera angle.',
 '09 Red depot':'Collect the depot and show Bessie firing the collected load.',
 '10 Blue depot':'Seven seconds: keep pickup and shooting at real time; compress the retreat and aiming segment.',
 '11 Finale':'Let Fuel stop moving, retain three quiet seconds, then fade out.'
}
clock=0
for n,cut in enumerate(cuts):
    title,angle,source,parts,caption=cut
    duration=write(dest/(title+'.wpilog'),[cut])/1000000
    guide.append(f'| {clock:.1f} - {clock+duration:.1f} s | {title} | {angle} | {notes[title]} |')
    start=clock+(duration-3 if n==len(cuts)-1 else 0)
    subs.append(f'{n+1}\n{stamp(start)} --> {stamp(min(clock+duration,start+4))}\n{caption}\n')
    clock+=duration
assert abs(clock-director_duration)<1e-6
# These generated takes have been replaced by the blue-alliance shot.
for obsolete in ('08 Original.wpilog','08 Repeat.wpilog','09 Finale.wpilog',
                 '03 Ramp.wpilog','05 Pickup.wpilog','07 Traffic.wpilog'):
    (dest/obsolete).unlink(missing_ok=True)
guide+=['','The two full source logs matched byte for byte. SHA-256: '+hashlib.sha256(src.read_bytes()).hexdigest(),'', 'This kit contains playback data and editing cues. Camera movement is recorded. Overlays, music and final video export are manual.']
(dest/'Shot list.md').write_text('\n'.join(guide)+'\n',encoding='utf-8')
(dest/'Captions.srt').write_text('\n'.join(subs),encoding='utf-8')
with zipfile.ZipFile(base/'RebuiltDirector.zip','w',zipfile.ZIP_DEFLATED,compresslevel=2) as z:
    for p in dest.iterdir():z.write(p,p.name)
    import os
    for item in ('config.json','model.glb'):
        z.write(Path(os.environ['APPDATA'])/'AdvantageScope/userAssets/Robot_5584Director'/item,'Robot_5584Director/'+item)
    for item in ('config.json','model.glb','model_0.glb','model_1.glb'):
        z.write(Path(os.environ['APPDATA'])/'AdvantageScope/userAssets/Robot_Bessie2026Red'/item,'Robot_Bessie2026Red/'+item)
with zipfile.ZipFile(base/'RebuiltDirector.zip') as z:assert z.testzip() is None
print(clock,len(list(dest.iterdir())))

