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
_,second=read(repeat)
other,contact=read(release/'RebuiltContact.wpilog')
_,rollback=read(release/'RebuiltRollback.wpilog')
_,intake=read(release/'RebuiltIntake.wpilog')
import math
rollback['HeightM']={}
rollback['PitchDeg']={}
for t,p in rollback['Bessie'].items():
    _,_,z,w,x,y,qz=struct.unpack('<7d',p)
    rollback['HeightM'][t]=struct.pack('<d',z)
    rollback['PitchDeg'][t]=struct.pack('<d',math.degrees(math.asin(max(-1,min(1,2*(w*y-qz*x))))))
impact=next(t//20000 for t,v in contact['KitSpeed'].items() if struct.unpack('<d',v)[0]>.001)
# Leave space for Bessie's protruding intake as well as the bumper footprint.
clearance=.25
def approach_gap(frame):
    a=struct.unpack('<7d',contact['Bessie'][frame*20000])
    b=struct.unpack('<7d',contact['KitBots'][frame*20000])
    return max(abs(a[0]-b[0])-.87,abs(a[1]-b[1])-.87)
before_contact=max(i for i in range(impact) if approach_gap(i)>=clearance)
print('Impact',impact,'freeze',before_contact,'gap',approach_gap(before_contact))
def first_count(name,threshold):
    return next(t//20000 for t,v in first[name].items() if int.from_bytes(v,'little')>=threshold)
crest=max(range(150),key=lambda i:struct.unpack('<d',first['HeightM'][i*20000])[0])
def intake_count(threshold):
    return next(t//20000 for t,v in intake['Inventory'].items() if int.from_bytes(v,'little')>=threshold)
pickup=intake_count(1)
half=intake_count(8)
full=intake_count(16)
intake_end=5*round((full+25)/5)
# Each segment defines its output duration and the range of recorded 20 ms frames.
cuts=[
 ('01 Volley','Arc',first,[(2,300,353),(2,353,353),(1.3,353,418)],'Bessie  •  Team 5584'),
 ('02 Rush','Wide',first,[(9,0,450)],'408 Fuel. Three robots. One shared field.'),
 ('03 Ramp','Ramp',rollback,[(1,0,0),(3,0,150)],'Coast mode: gravity pulls Bessie downhill.'),
 ('04 Contact','Contact',contact,[((before_contact-4)*.02,4,before_contact),(1,before_contact,before_contact),((149-before_contact)*.02,before_contact,149)],'Off-centre contact turns the stationary KitBot.'),
 ('05 Pickup','Intake',intake,[(half*.02,0,half),(1,half,half),((intake_end-half)*.02,half,intake_end)],'Fuel disappears into the hopper.'),
 ('06 Flight','Hub',first,[(1,300,350),(2,350,350),(3,350,500)],'Follow the arc into the red hub.'),
 ('07 Traffic','Overhead',first,[(10,1500,2000)],'Loose Fuel returns to midfield.'),
 ('08 Repeat','Wide',second,[(9,0,450)],'Two independent runs. Identical recordings.'),
 ('09 Finale','Wide',first,[(7,4050,4400),(2,4400,4400)],'Thanks to Team 4414 for the OpenAI credits.')
]
cameras={
 'Wide':([.06,11.27,7.63],[0,.5,0]),
 'Arc':([6.3,3.5,5.7],[4.9,1.45,.9]),
 'Ramp':([2.13,1.45,3.2345],[3.03,.25,1.5745]),
 'Contact':([.15,4.3,1.8],[.1,.4,.15]),
 'Intake':([1.25,3.2,3.35],[1.12,.25,1.5]),
 'Hub':([2.7,3.85,4.35],[4.45,1.5,.58]),
 'Overhead':([0,12,.12],[0,.1,0])}
layout=json.loads(Path('docs/Rebuilt2026.json').read_text())
layout['hubs'][0]['state']['sidebar']={'width':320,'expanded':['/Playback']}
tabs=layout['hubs'][0]['state']['tabs']['tabs']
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
    'Contact': ((8.6, 1.1, 3.7), (7.9, 1.1, 3.4), (8.35, 3.8, .35)),
    'Intake': ((10.1, .8, 2.4), (9.1, .85, 2.25), (9.6, 2.46, .2)),
    'Hub': ((15.4, .35, 3.25), (12.1, .25, 3.45), (13.12, 3.15, 1.47)),
    'Overhead': ((8.27, 3.9, 8.8), (8.27, 3.9, 7.3), (8.27, 4, 0))
}

def camera_pose(angle, u):
    start, end, focus = shots[angle]
    if angle=='Arc':
        seconds=5.3*u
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
        u = min(1, max(0, (6*u-1)/2))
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
    if name not in ('Bessie','KitBots','Fuel','FuelIds') or u<1e-8:return raw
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
    if title=='09 Finale' and first==last:mode='COMPLETE'
    feature={'01 Volley':'Shot arc','02 Rush':'Shared world','03 Ramp':'Rollback',
             '04 Contact':'Contact','05 Pickup':'Intake','06 Flight':'Trajectory',
             '07 Traffic':'Fuel traffic','08 Repeat':'Repeatability','09 Finale':'Finale'}[title]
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
                            data=smooth(source,name,frame) if name in source else (b'' if name in ('Fuel','KitBots','FuelIds') else bytes(8))
                            emit(k,t,data)
                        previous=frame
                    output_frame+=1
                    t=round(output_frame*1000000/60)
        emit(ids['Shot'],t,title.encode())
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
'The KitBot contact test is separate from the three-robot run. Both actors brake after impact. The hub count includes both sides.','',
'| Time | Take | View | Capture cue |','|---|---|---|---|']
notes=['Start on the first volley. Cut on the first held arc.','Hard cut back to the untouched midfield pile.','Starts powerless on the ramp. Hold briefly, then show downhill rollback at normal speed.',f'Freeze before contact with a visible gap (source frame {before_contact}). Add contact sound when motion resumes.','Show the straight intake approach. Inventory rises from 0 to 16. Hold at 8.','The camera moves during the two-second hold. Resume at normal speed into the red hub.','One continuous overhead take. No jumps between cycles.','Put 08 Original and 08 Repeat side by side at matching times.','End on the final count. Fade audio across the last three seconds.']
clock=0
for n,cut in enumerate(cuts):
    title,angle,source,parts,caption=cut
    duration=write(dest/(title+'.wpilog'),[cut])/1000000
    if title=='08 Repeat':write(dest/'08 Original.wpilog',[(title,angle,first,parts,caption)])
    guide.append(f'| {clock:.1f} - {clock+duration:.1f} s | {title} | {angle} | {notes[n]} |')
    start=clock+(duration-3 if n==8 else 0)
    subs.append(f'{n+1}\n{stamp(start)} --> {stamp(min(clock+duration,start+4))}\n{caption}\n')
    clock+=duration
assert abs(clock-director_duration)<1e-6
assert (dest/'08 Original.wpilog').read_bytes()==(dest/'08 Repeat.wpilog').read_bytes()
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

