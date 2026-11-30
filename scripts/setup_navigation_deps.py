#!/usr/bin/env python3
"""Download and extract pinned Nav2 dependencies into this workspace only."""
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess

ROOT=Path('/mnt/walker-slam')
PACKAGES=['ros-humble-nav2-smac-planner','ros-humble-nav2-mppi-controller','nlohmann-json3-dev']


def main():
    if platform.system()!='Linux' or platform.machine()!='aarch64' or not (ROOT/'scripts/env.sh').is_file():
        raise RuntimeError('Run only inside the audited Jetson workspace')
    directory=ROOT/'deps/navigation';debs=directory/'debs';prefix=directory/'root'
    debs.mkdir(parents=True,exist_ok=True);prefix.mkdir(exist_ok=True)
    manifest_path=directory/'manifest.json'
    environment=dict(os.environ,LC_ALL='C')
    if manifest_path.exists():
        manifest=json.loads(manifest_path.read_text());packages=[(p['name'],p['version']) for p in manifest['packages']]
    else:
        simulated=subprocess.check_output(['apt-get','--simulate','--no-install-recommends','install',*PACKAGES],text=True,env=environment)
        if any(line.startswith('Remv ') for line in simulated.splitlines()):raise RuntimeError('Dependency resolver proposes removals; inspect compatibility')
        packages=re.findall(r'^Inst (\S+)(?: \[[^]]+\])? \((\S+) ',simulated,re.M)
        if not packages or len(packages)>100:raise RuntimeError('Unexpected dependency resolution size')
        manifest=dict(schema=1,architecture='aarch64',ros_distro='humble',requested=PACKAGES,packages=[])
    records=[]
    for name,version in packages:
        matches=[]
        for path in debs.glob('*.deb'):
            info=subprocess.check_output(['dpkg-deb','-f',str(path),'Package','Version'],text=True).splitlines()
            if info==['Package: '+name.split(':')[0],'Version: '+version]:matches.append(path)
        if not matches:
            subprocess.run(['apt-get','download',name+'='+version],cwd=debs,env=environment,check=True,timeout=180)
            for path in debs.glob('*.deb'):
                info=subprocess.check_output(['dpkg-deb','-f',str(path),'Package','Version'],text=True).splitlines()
                if info==['Package: '+name.split(':')[0],'Version: '+version]:matches.append(path)
        if len(matches)!=1:raise RuntimeError('Could not identify downloaded package '+name)
        path=matches[0];sha=hashlib.sha256(path.read_bytes()).hexdigest()
        previous=next((p for p in manifest['packages'] if p['name']==name),None)
        if previous and previous['sha256']!=sha:raise RuntimeError('Pinned dependency checksum mismatch: '+name)
        subprocess.run(['dpkg-deb','-x',str(path),str(prefix)],check=True)
        records.append(dict(name=name,version=version,filename=path.name,sha256=sha))
        print('Extracted',name,version,flush=True)
    manifest['packages']=records
    # Debian CMake exports contain absolute install paths. Relocate only paths
    # actually supplied by our extracted prefix, leaving system dependencies intact.
    for path in prefix.rglob('*.cmake'):
        original=path.read_text()
        relocated=re.sub(r'/(?:opt/ros/humble|usr)/(?:[A-Za-z0-9_+./-]+)',
            lambda match: str(prefix/match[0].lstrip('/')) if (prefix/match[0].lstrip('/')).exists() else match[0],original)
        if relocated!=original:path.write_text(relocated)
    manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
    print('Navigation dependencies ready:',prefix,flush=True)


if __name__=='__main__':main()
