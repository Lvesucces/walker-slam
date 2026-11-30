"""Bounded explanatory geometry; never changes a collision or coverage decision."""
import math
from .geometry import transformed,wrap


def enrich(detail,grid,transform,observed_at):
    if not detail:return None
    w,h,r=grid['width'],grid['height'],grid['resolution'];ox,oy=grid['origin'][:2]
    pose=detail['pose'];position=transformed([pose[:2]],transform)[0]
    out={k:detail[k] for k in ('kind','stage','cell_count','truncated')}
    out.update(frame_id='walker_prior_map',observed_at=float(observed_at),resolution=r,
        pose=[*position,wrap(pose[2]+transform[2])],polygon=transformed(detail['polygon'],transform),cells=[])
    prior_cells=grid.get('prior_cells',grid['cells']);live_cells=grid.get('live_cells')
    for c in detail['cells'][:128]:
        x,y=c['index']
        if not 0<=x<w or not 0<=y<h:continue
        i=y*w+x;value=grid['cells'][i];prior=prior_cells[i];live=live_cells[i] if live_cells is not None else 0
        source='coverage_unknown' if grid.get('coverage') else 'live_and_historical' if live==100 and prior==100 else 'live' if live==100 else 'historical_unknown' if value in (255,-1) else 'historical'
        left,bottom=ox+x*r,oy+y*r
        cell=dict(value=255 if value in (255,-1) else 100,source=source,
            center=transformed([[left+r/2,bottom+r/2]],transform)[0],
            polygon=transformed([[left,bottom],[left+r,bottom],[left+r,bottom+r],[left,bottom+r]],transform))
        evidence=grid.get('observation_evidence')
        if live==100 and evidence:
            er=evidence['resolution'];ex,ey=evidence['origin'][:2]
            corners=transformed([[left,bottom],[left+r,bottom],[left+r,bottom+r],[left,bottom+r]],grid.get('evidence_transform',[0.,0.,0.]))
            x0=max(0,math.floor((min(p[0] for p in corners)-ex)/er+1e-8));x1=min(evidence['width'],math.ceil((max(p[0] for p in corners)-ex)/er-1e-8))
            y0=max(0,math.floor((min(p[1] for p in corners)-ey)/er+1e-8));y1=min(evidence['height'],math.ceil((max(p[1] for p in corners)-ey)/er-1e-8))
            seen=[evidence['last_seen'][j*evidence['width']+k] for j in range(y0,y1) for k in range(x0,x1)]
            seen=[float(v) for v in seen if math.isfinite(v)]
            if seen:cell['latest_hit_age_s']=max(0.,observed_at-max(seen))
        out['cells'].append(cell)
    return out
