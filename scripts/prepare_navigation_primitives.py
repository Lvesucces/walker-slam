#!/usr/bin/env python3
"""Generate forward-only primitives from explicit measured motion configuration."""
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile

ROOT=Path('/mnt/walker-slam')


def prepare(profile,resolution,root=ROOT):
    from walker_navigation.geometry import validate_profile
    checked=validate_profile(profile)
    if checked['missing']:raise ValueError('Physical configuration is incomplete')
    if not .02<=resolution<=.5:raise ValueError('Unsupported grid resolution')
    config=dict(motion_model='ackermann',turning_radius=profile['motion']['min_turning_radius'],grid_resolution=resolution,stopping_threshold=5,num_of_headings=16)
    manifest=json.loads((root/'deps/navigation/generator-manifest.json').read_text())
    key=hashlib.sha256(json.dumps(dict(config=config,generator=manifest),sort_keys=True,separators=(',',':')).encode()).hexdigest()
    directory=root/'data/navigation_primitives';directory.mkdir(parents=True,exist_ok=True)
    target=directory/(key+'.json')
    if not target.exists():
        for name,sha in manifest['files'].items():
            if hashlib.sha256((root/'deps/navigation/lattice'/name).read_bytes()).hexdigest()!=sha:raise ValueError('Generator source changed')
        sys.path.insert(0,str(root/'deps/navigation/lattice'))
        from lattice_generator import LatticeGenerator
        from generate_motion_primitives import write_to_json
        trajectories=LatticeGenerator(config).run()
        fd,temp=tempfile.mkstemp(prefix=key+'.',dir=directory);os.close(fd)
        try:
            write_to_json(Path(temp),trajectories,config)
            with open(temp,'rb') as stream:os.fsync(stream.fileno())
            os.replace(temp,target)
        finally:
            if os.path.exists(temp):os.unlink(temp)
    data=json.loads(target.read_text());metadata=data['lattice_metadata']
    if any(metadata.get(k)!=v for k,v in config.items()):raise ValueError('Motion primitive metadata mismatch')
    return key


if __name__=='__main__':
    # Only a fixed profile path is read. Runtime owns the resolution argument.
    profile=json.loads((ROOT/'config/navigation.json').read_text())
    print(prepare(profile,float(sys.argv[1])))
