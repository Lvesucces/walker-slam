#!/usr/bin/env python3
"""Fetch a pinned upstream lattice generator and a project-local Rtree wheel."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import urllib.request

ROOT=Path('/mnt/walker-slam')
COMMIT='3c3db59d6969d8ecee8e68468693d006397f4a0c'
FILES=('constants.py','helper.py','lattice_generator.py','trajectory.py','trajectory_generator.py','generate_motion_primitives.py')


def main():
    directory=ROOT/'deps/navigation';source=directory/'lattice';source.mkdir(parents=True,exist_ok=True)
    manifest_path=directory/'generator-manifest.json'
    old=json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    records={}
    for name in FILES:
        path=source/name
        if not path.exists():
            url='https://raw.githubusercontent.com/ros-navigation/navigation2/'+COMMIT+'/nav2_smac_planner/lattice_primitives/'+name
            with urllib.request.urlopen(url,timeout=60) as response:data=response.read(2*1024*1024)
            path.write_bytes(data)
        records[name]=hashlib.sha256(path.read_bytes()).hexdigest()
        if old and old['files'].get(name)!=records[name]:raise RuntimeError('Generator checksum mismatch')
    wheels=directory/'wheels';wheels.mkdir(exist_ok=True)
    if not list(wheels.glob('rtree-1.4.1-*.whl')):
        subprocess.run([sys.executable,'-m','pip','download','--only-binary=:all:','--no-deps','--dest',str(wheels),'Rtree==1.4.1'],check=True,timeout=180)
    wheel=next(wheels.glob('rtree-1.4.1-*.whl'));sha=hashlib.sha256(wheel.read_bytes()).hexdigest()
    if old and old['wheel']['sha256']!=sha:raise RuntimeError('Rtree checksum mismatch')
    target=directory/'python'
    if not (target/'rtree').is_dir():
        subprocess.run([sys.executable,'-m','pip','install','--no-index','--no-deps','--target',str(target),str(wheel)],check=True,timeout=90)
    manifest_path.write_text(json.dumps(dict(commit=COMMIT,files=records,wheel=dict(name=wheel.name,sha256=sha)),indent=2)+'\n')
    print('Pinned lattice generator ready')


if __name__=='__main__':main()
