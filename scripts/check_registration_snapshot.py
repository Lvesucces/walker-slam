#!/usr/bin/env python3
"""Offline known-transform check. Never a substitute for field localization."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from localization_maps import inspect_map,read_pcd

def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_id');args=parser.parse_args()
    root=Path('/mnt/walker-slam');entry=inspect_map(root,args.map_id)
    raw,n=read_pcd(root/'data/maps'/args.map_id/'map.pcd')
    points=np.frombuffer(raw,dtype='<f4').reshape(-1,4)
    center=np.median(points[:,:2],axis=0)
    selected=points[(points[:,0]<center[0]+4)&(points[:,0]>center[0]-4)&(points[:,1]<center[1]+5)&(points[:,1]>center[1]-5)].copy()
    yaw=2.2;c,s=np.cos(yaw),np.sin(yaw);rot=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    translation=np.array([2.1,-1.7,.15]);selected[:,:3]=(selected[:,:3]-translation)@rot
    header=f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(selected)}\nHEIGHT 1\nPOINTS {len(selected)}\nDATA binary\n'
    with tempfile.TemporaryDirectory(prefix='registration-check-',dir=root/'.runtime') as directory:
        source=Path(directory)/'source.pcd';source.write_bytes(header.encode()+selected.astype('<f4').tobytes())
        binary=root/'install/walker_localization/lib/walker_localization/walker_register'
        proc=subprocess.run([str(binary),'--target',str(root/'data/maps'/args.map_id/'map.pcd'),'--source',str(source),'--seed','42'],capture_output=True,text=True,timeout=35,check=True)
        result=json.loads(proc.stdout.splitlines()[-1]);t=np.array(result['transform']).reshape(4,4)
        result.update(map_id=args.map_id,source_points=len(selected),translation_error_m=float(np.linalg.norm(t[:3,3]-translation)),
            rotation_error_deg=float(np.degrees(np.arccos(np.clip((np.trace(t[:3,:3]@rot.T)-1)/2,-1,1)))),
            limitation='Source is cropped/transformed from reference itself; not independent live data.')
        print(json.dumps(result,ensure_ascii=False,indent=2))
        return 0 if result['valid'] and result['translation_error_m']<.2 and result['rotation_error_deg']<5 else 1

if __name__=='__main__':raise SystemExit(main())
