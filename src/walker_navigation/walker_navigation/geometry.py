"""Conservative planar rig geometry and explicit physical configuration."""
import copy
import hashlib
import json
import math


def finite(value, low=-1e6, high=1e6):
    return type(value) in (int,float) and math.isfinite(value) and low <= value <= high


def wrap(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


def normalize(q):
    if len(q)!=4 or not all(finite(x) for x in q): raise ValueError('Invalid rotation')
    norm=math.sqrt(sum(x*x for x in q))
    if not .99 <= norm <= 1.01: raise ValueError('Rotation is not normalized')
    return [v/norm for v in q]


def multiply(a,b):
    x,y,z,w=a;u,v,t,s=b
    return [w*u+x*s+y*t-z*v,w*v-x*t+y*s+z*u,w*t+x*v-y*u+z*s,w*s-x*u-y*v-z*t]


def conjugate(q):return [-q[0],-q[1],-q[2],q[3]]


def rotate(q,p):
    return multiply(multiply(q,[*p,0]),conjugate(q))[:3]


def slerp(a,b,f):
    dot=sum(x*y for x,y in zip(a,b))
    if dot<0:b=[-v for v in b];dot=-dot
    if dot>.9995:
        q=[x+(y-x)*f for x,y in zip(a,b)];n=math.sqrt(sum(v*v for v in q));return [v/n for v in q]
    angle=math.acos(max(-1,min(1,dot)))
    return [(math.sin((1-f)*angle)*x+math.sin(f*angle)*y)/math.sin(angle) for x,y in zip(a,b)]


def compose_pose(pose,transform):
    a=normalize(pose['rotation']);b=normalize(transform['rotation'])
    if len(pose['position'])!=3 or len(transform['translation'])!=3 or not all(finite(v) for v in [*pose['position'],*transform['translation']]):raise ValueError('Invalid translation')
    offset=rotate(a,transform['translation']);q=multiply(a,b)
    return dict(position=[v+d for v,d in zip(pose['position'],offset)],rotation=q,
                yaw=math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2)))


def convex(vertices):
    if not isinstance(vertices,list) or not 3<=len(vertices)<=32 or any(not isinstance(v,list) or len(v)!=2 or not all(finite(x,-20,20) for x in v) for v in vertices):raise ValueError('Invalid rig vertices')
    area=sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(vertices,vertices[1:]+vertices[:1]))
    if abs(area)<1e-4:raise ValueError('Degenerate rig footprint')
    points=[list(v) for v in (vertices if area>0 else vertices[::-1])]
    for i,b in enumerate(points):
        a=points[i-1];c=points[(i+1)%len(points)]
        if (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])<=1e-8:raise ValueError('Footprint must be strictly convex')
    # The reference origin must lie within the physical envelope.
    if any((b[0]-a[0])*(-a[1])-(b[1]-a[1])*(-a[0]) < -1e-8 for a,b in zip(points,points[1:]+points[:1])):raise ValueError('Rig reference point is outside footprint')
    return points


def expand(vertices,margin):
    lines=[]
    for a,b in zip(vertices,vertices[1:]+vertices[:1]):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
        lines.append(([a[0]+margin*dy/length,a[1]-margin*dx/length],[dx,dy]))
    output=[]
    for i,(p,d) in enumerate(lines):
        q,e=lines[i-1];cross=d[0]*e[1]-d[1]*e[0]
        if abs(cross)<1e-9:raise ValueError('Degenerate expanded footprint')
        t=((q[0]-p[0])*e[1]-(q[1]-p[1])*e[0])/cross
        output.append([p[0]+t*d[0],p[1]+t*d[1]])
    return output


def validate_profile(config):
    if not isinstance(config,dict) or config.get('schema')!=1:raise ValueError('Unsupported navigation profile')
    p=copy.deepcopy(config);missing=[k for k in ('geometry','imu_to_base','ground','motion') if p.get(k) is None]
    g=p.get('geometry')
    if g is not None:
        g['vertices']=convex(g['vertices'])
        if not finite(g.get('margin'),0,2) or not finite(g.get('z_min'),0,10) or not finite(g.get('z_max'),0,10) or g['z_min']>=g['z_max']:raise ValueError('Invalid rig height/margin')
        if 'planar_margin' in g and not finite(g['planar_margin'], 0, 2):
            raise ValueError('Invalid planar collision margin')
        boxes=g.get('self_boxes',[])
        if not isinstance(boxes,list) or len(boxes)>64:raise ValueError('Invalid measured entity boxes')
        for box in boxes:
            if not isinstance(box,dict) or type(box.get('verified')) is not bool or any(len(box.get(k,[]))!=3 or not all(finite(v,-20,20) for v in box[k]) for k in ('min','max')) or any(a>=b for a,b in zip(box['min'],box['max'])):raise ValueError('Invalid measured entity box')
    t=p.get('imu_to_base')
    if t is not None:
        if len(t.get('translation',[]))!=3 or not all(finite(x,-20,20) for x in t['translation']):raise ValueError('Invalid IMU-to-base translation')
        t['rotation']=normalize(t['rotation'])
    ground=p.get('ground')
    if ground is not None and (not all(finite(ground.get(k),-100,100) for k in ('local_z','prior_z')) or not finite(ground.get('tolerance'),0,.2)):raise ValueError('Invalid ground calibration')
    if ground is not None and 'obstacle_min_height' in ground and not finite(ground['obstacle_min_height'],0,.25):raise ValueError('Invalid obstacle floor cutoff')
    m=p.get('motion')
    if m is not None:
        if m.get('model') not in ('forward_arc', 'diff_drive'):raise ValueError('Only explicit forward-arc or diff-drive preview is supported')
        for key,upper in dict(min_turning_radius=20,max_speed=2,max_yaw_rate=3,max_acceleration=3,max_yaw_acceleration=5,goal_position_tolerance=.5,goal_yaw_tolerance=.5).items():
            if not finite(m.get(key),1e-4,upper):raise ValueError('Invalid motion parameter: '+key)
    obs=p.setdefault('observation',{})
    defaults=dict(window_m=8.,voxel_resolution=.1,max_voxels=500000,max_points=200000,max_rays=2000,rays_validated=False,max_pose_gap=.15,max_imu_gap=.03,max_rotation_residual=.01,position_error_bound=None,validation_id=None)
    for k,v in defaults.items():obs.setdefault(k,v)
    if not finite(obs['window_m'],1,20) or not finite(obs['voxel_resolution'],.025,.25) or type(obs['max_voxels']) is not int or not 1<=obs['max_voxels']<=1000000:raise ValueError('Invalid observation bounds')
    if type(obs['rays_validated']) is not bool:raise ValueError('Invalid ray validation state')
    for k,cap in (('max_points',200000),('max_rays',10000)):
        if type(obs[k]) is not int or not 1<=obs[k]<=cap:raise ValueError('Invalid observation limit')
    for k,cap in (('max_pose_gap',.5),('max_imu_gap',.1),('max_rotation_residual',.1)):
        if not finite(obs[k],1e-6,cap):raise ValueError('Invalid observation timing budget')
    if obs['rays_validated'] and (not finite(obs.get('position_error_bound'),0,.1) or not isinstance(obs.get('validation_id'),str) or not obs['validation_id']):raise ValueError('Timed rays need a recorded error-bound validation')
    if g is not None:
        radius=max(math.hypot(*v) for v in footprint(p,obs['voxel_resolution']/2))
        horizon=3.*m['max_speed'] if m else 0.
        if obs['window_m']/2<radius+horizon+2*obs['voxel_resolution']:raise ValueError('Observation window cannot contain whole rig and three-second preview')
        depth=math.ceil((g['z_max']-g['z_min']+2*g['margin']+2*(ground or {}).get('tolerance',0))/obs['voxel_resolution'])
        if math.ceil(obs['window_m']/obs['voxel_resolution'])**2*max(1,depth)>obs['max_voxels']:raise ValueError('Rig observation volume exceeds voxel budget')
    encoded=json.dumps(p,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
    return dict(config=p,missing=missing,state='geometry_unconfigured' if any(k!='motion' for k in missing) else 'motion_model_unconfigured' if missing else 'configured',hash=hashlib.sha256(encoded).hexdigest())


def obstacle_height_bounds(profile,frame):
    """Separate floor classification from the padded physical collision volume."""
    g=profile['geometry'];ground=profile['ground'];z=ground[frame+'_z']
    margin=g['margin']+ground['tolerance']
    lo=z+g['z_min']-margin;hi=z+g['z_max']+margin
    if 'obstacle_min_height' in ground:lo=max(lo,z+ground['obstacle_min_height'])
    return lo,hi


def footprint(profile,extra_margin=0.):
    g=profile.get('geometry')
    if g is None:raise ValueError('geometry_unconfigured')
    # The original margin still defines the height and attitude tolerances.
    planar_margin = g.get('planar_margin', g['margin'])
    return expand(convex(g['vertices']), planar_margin + extra_margin)


def transformed(vertices,pose):
    x,y,yaw=pose[:3];c,s=math.cos(yaw),math.sin(yaw)
    return [[x+c*u-s*v,y+s*u+c*v] for u,v in vertices]


def overlaps_cell(polygon,x,y,resolution):
    corners=[[x,y],[x+resolution,y],[x+resolution,y+resolution],[x,y+resolution]]
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        nx,ny=-(b[1]-a[1]),b[0]-a[0]
        p=[nx*u+ny*v for u,v in polygon];q=[nx*u+ny*v for u,v in corners]
        if max(p)<min(q)-1e-9 or max(q)<min(p)-1e-9:return False
    return not (max(v[0] for v in polygon)<x or min(v[0] for v in polygon)>x+resolution or max(v[1] for v in polygon)<y or min(v[1] for v in polygon)>y+resolution)


def samples(poses,radius,step):
    if not poses or len(poses)>10000 or any(len(p)!=3 or not all(finite(v) for v in p) for p in poses):raise ValueError('Invalid path')
    yield poses[0];total=1
    for a,b in zip(poses,poses[1:]):
        yaw=wrap(b[2]-a[2]);n=max(1,math.ceil((math.hypot(b[0]-a[0],b[1]-a[1])+radius*abs(yaw))/step))
        total+=n
        if total>20000:raise ValueError('Sweep sampling budget exceeded')
        for i in range(1,n+1):yield (a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n,a[2]+yaw*i/n)


def check_sweep(poses,grid,profile,max_checks=2000000):
    w,h,res=grid['width'],grid['height'],grid['resolution'];ox,oy=grid['origin'][:2];cells=grid['cells']
    if not 0<w<=800 or not 0<h<=800 or len(cells)!=w*h or not finite(res,1e-4,1):raise ValueError('Invalid collision grid')
    vertices=footprint(profile,res/2);radius=max(math.hypot(*v) for v in vertices);checks=0
    try:
        for step,pose in enumerate(samples(poses,radius,res/2)):
            polygon=transformed(vertices,pose);xs=[v[0] for v in polygon];ys=[v[1] for v in polygon]
            detail=dict(stage='start' if step==0 else 'sweep',pose=list(pose),polygon=polygon,resolution=res,cells=[],cell_count=0,truncated=False)
            if min(xs)<ox or min(ys)<oy or max(xs)>=ox+w*res or max(ys)>=oy+h*res:return dict(valid=False,reason='outside_map',checked=checks,diagnostic=dict(detail,kind='outside_map'))
            left,right=math.floor((min(xs)-ox)/res),math.floor((max(xs)-ox)/res)
            bottom,top=math.floor((min(ys)-oy)/res),math.floor((max(ys)-oy)/res)
            kinds=set();first_reason=None
            for y in range(bottom,top+1):
                for x in range(left,right+1):
                    checks+=1
                    if checks>max_checks:return dict(valid=False,reason='collision_budget',checked=checks)
                    value=cells[y*w+x]
                    if value and overlaps_cell(polygon,ox+x*res,oy+y*res,res):
                        kind='unknown' if value in (-1,255) else 'occupied';kinds.add(kind)
                        if first_reason is None:first_reason='unknown' if kind=='unknown' else 'collision'
                        detail['cell_count']+=1
                        if len(detail['cells'])<128:detail['cells'].append(dict(index=[x,y],center=[ox+(x+.5)*res,oy+(y+.5)*res],value=255 if kind=='unknown' else 100))
            if kinds:
                detail.update(kind='mixed' if len(kinds)>1 else next(iter(kinds)),truncated=detail['cell_count']>128)
                return dict(valid=False,reason=first_reason,checked=checks,diagnostic=detail)
    except ValueError as exc:return dict(valid=False,reason=str(exc),checked=checks)
    return dict(valid=True,reason='historical_grid_clear',checked=checks)


def motion_valid(poses,profile):
    m=profile.get('motion')
    if not m or not poses or any(len(p)!=3 or not all(finite(v) for v in p) for p in poses):return False
    allow_in_place = m.get('model') == 'diff_drive'
    for a,b in zip(poses,poses[1:]):
        dx,dy=b[0]-a[0],b[1]-a[1];distance=math.hypot(dx,dy);angle=wrap(b[2]-a[2]);heading=a[2]+angle/2
        if distance<1e-5:
            if not allow_in_place and abs(angle)>1e-4:return False
            continue
        if dx*math.cos(heading)+dy*math.sin(heading)<-1e-6:return False
        if abs(-dx*math.sin(heading)+dy*math.cos(heading))>max(.002,distance*.1):return False
        if not allow_in_place and abs(angle)>1e-6 and distance/(2*math.sin(abs(angle)/2))<m['min_turning_radius']*.98:return False
    return True
