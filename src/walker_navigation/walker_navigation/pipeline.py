"""Map assembly in explicit frames; edited history never overrides live obstacles."""
import math
from .geometry import transformed,wrap,obstacle_height_bounds


def prior_grid(grid,base_cells,points,profile):
    cells=bytearray(grid['cells']);w,h,res=grid['width'],grid['height'],grid['resolution'];ox,oy=grid['origin'][:2]
    lo,hi=obstacle_height_bounds(profile,'prior')
    for px,py,pz in points:
        if not all(math.isfinite(v) for v in (px,py,pz)) or not lo<=pz<=hi:continue
        x,y=math.floor((px-ox)/res),math.floor((py-oy)/res)
        if not 0<=x<w or not 0<=y<h:continue
        i=y*w+x
        # A reviewed erasure is a static-map edit; live observations still win later.
        if base_cells[i]==100 and grid['cells'][i]==0:continue
        if cells[i]!=255:cells[i]=100
    return dict(grid,cells=bytes(cells))


def merge_observation(grid,occupied):
    if len(grid['cells'])!=len(occupied):raise ValueError('Mismatched observation shape')
    return dict(grid,cells=bytes(100 if live==100 else old for old,live in zip(grid['cells'],occupied)))


def to_prior(pose,transform):
    x,y=transformed([pose[:2]],transform)[0]
    return [x,y,wrap(pose[2]+transform[2])]


def to_local(pose,transform):
    dx,dy=pose[0]-transform[0],pose[1]-transform[1];c,s=math.cos(transform[2]),math.sin(transform[2])
    return [c*dx+s*dy,-s*dx+c*dy,wrap(pose[2]-transform[2])]


def resample_prior(source,origin,width,resolution,transform):
    w,h,r=source['width'],source['height'],source['resolution'];ox,oy=source['origin'][:2];data=source['cells'];cells=bytearray(width*width)
    for y in range(width):
        for x in range(width):
            left,bottom=origin[0]+x*resolution,origin[1]+y*resolution
            corners=transformed([[left,bottom],[left+resolution,bottom],[left+resolution,bottom+resolution],[left,bottom+resolution]],transform)
            # Bounding-cell union is conservative even for a rotated local grid.
            x0=math.floor((min(v[0] for v in corners)-ox)/r+1e-8);x1=math.ceil((max(v[0] for v in corners)-ox)/r-1e-8)-1
            y0=math.floor((min(v[1] for v in corners)-oy)/r+1e-8);y1=math.ceil((max(v[1] for v in corners)-oy)/r-1e-8)-1
            value=255 if x0<0 or y0<0 or x1>=w or y1>=h else 0
            if value==0:
                for j in range(y0,y1+1):
                    for i in range(x0,x1+1):
                        v=data[j*w+i]
                        if v==100:value=100;break
                        if v==255:value=255
                    if value==100:break
            cells[y*width+x]=value
    return dict(width=width,height=width,resolution=resolution,origin=[*origin,0.],cells=bytes(cells))


def local_reference(path,actual_pose,transform,radius):
    points=[to_local(p,transform) for p in path]
    nearest=min(range(len(points)),key=lambda i:math.hypot(points[i][0]-actual_pose[0],points[i][1]-actual_pose[1]))
    out=[]
    for p in points[max(0,nearest-1):]:
        if math.hypot(p[0]-actual_pose[0],p[1]-actual_pose[1])>radius:
            if out:break
            continue
        out.append(p)
    if len(out)<2:raise ValueError('局部参考路径不足或已到达终点')
    return out


def fast_resample_prior(source,origin,width,resolution,transform):
    import numpy as np
    w,h,r=source['width'],source['height'],source['resolution'];ox,oy=source['origin'][:2]
    yy,xx=np.indices((width,width));x=origin[0]+xx*resolution;y=origin[1]+yy*resolution
    c,s=math.cos(transform[2]),math.sin(transform[2]);tx=transform[0]+c*x-s*y;ty=transform[1]+s*x+c*y
    cx=[0,c*resolution,-s*resolution,(c-s)*resolution];cy=[0,s*resolution,c*resolution,(s+c)*resolution]
    x0=np.floor((tx+min(cx)-ox)/r+1e-8).astype(int);x1=np.ceil((tx+max(cx)-ox)/r-1e-8).astype(int)-1
    y0=np.floor((ty+min(cy)-oy)/r+1e-8).astype(int);y1=np.ceil((ty+max(cy)-oy)/r-1e-8).astype(int)-1
    outside=(x0<0)|(y0<0)|(x1>=w)|(y1>=h);unknown=outside.copy();occupied=np.zeros_like(outside)
    sx,sy=int(np.max(x1-x0)+1),int(np.max(y1-y0)+1)
    if sx*sy>100:raise ValueError('Resampling cell budget exceeded')
    cells=np.frombuffer(bytes(source['cells']),np.uint8).reshape(h,w)
    for dy in range(sy):
        for dx in range(sx):
            iy,ix=y0+dy,x0+dx;valid=(~outside)&(iy<=y1)&(ix<=x1)
            values=cells[np.clip(iy,0,h-1),np.clip(ix,0,w-1)]
            occupied|=valid&(values==100);unknown|=valid&(values==255)
    result=np.where(occupied,100,np.where(unknown,255,0)).astype(np.uint8)
    return dict(width=width,height=width,resolution=resolution,origin=[*origin,0.],cells=result.tobytes())
