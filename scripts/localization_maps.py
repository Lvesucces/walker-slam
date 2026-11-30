"""Read-only, bounded catalog of this project's saved snapshots."""
import hashlib
import json
import math
from pathlib import Path
import re
import struct

FILES=('manifest.json','map.pcd','map.pgm','map.yaml','cloud_map.cdr','grid_map.cdr')
ID=re.compile(r'[0-9]{1,24}-[0-9]{1,24}\Z')
HASH=re.compile(r'[0-9a-f]{64}\Z')
MAX_FILE=64*1024*1024


def read_pcd(path):
    data=Path(path).read_bytes()
    pos=data.find(b'DATA binary\n',0,4096)
    if pos<0:raise ValueError('Only bounded binary XYZI snapshots are supported')
    header={}
    for line in data[:pos].decode('ascii').splitlines():
        if line and not line.startswith('#'):
            key,_,value=line.partition(' ');header[key]=value.strip()
    n=int(header.get('POINTS','0'))
    if not 200<=n<=200000 or header.get('FIELDS')!='x y z intensity' or header.get('SIZE')!='4 4 4 4' or header.get('TYPE')!='F F F F' or header.get('COUNT')!='1 1 1 1' or header.get('HEIGHT')!='1' or int(header.get('WIDTH','0'))!=n:
        raise ValueError('Unsupported PCD shape or fields')
    raw=data[pos+len(b'DATA binary\n'):]
    if len(raw)!=n*16:raise ValueError('Truncated PCD')
    if any(not all(math.isfinite(v) and abs(v)<1e6 for v in row) for row in struct.iter_unpack('<ffff',raw)):
        raise ValueError('Invalid PCD values')
    return raw,n


def inspect_map(root,map_id):
    if not isinstance(map_id,str) or not ID.fullmatch(map_id):raise ValueError('Invalid snapshot ID')
    base=Path(root)/'data/maps';directory=base/map_id
    if directory.is_symlink() or directory.resolve().parent!=base.resolve() or not directory.is_dir():raise ValueError('Snapshot path is invalid')
    hashes={};total=0
    for name in FILES:
        p=directory/name
        if p.is_symlink() or not p.is_file() or not 0<p.stat().st_size<=MAX_FILE:raise ValueError('Snapshot file invalid: '+name)
        data=p.read_bytes();total+=len(data);hashes[name]=hashlib.sha256(data).hexdigest()
    if total>128*1024*1024:raise ValueError('Snapshot too large')
    manifest=json.loads((directory/'manifest.json').read_text())
    if manifest.get('frame')!='walker_map':raise ValueError('Unsupported reference frame')
    for kind in ('cloud','grid'):
        if hashes[kind+'_map.cdr']!=manifest.get(kind+'_cdr_sha256'):raise ValueError('Snapshot CDR checksum mismatch')
    _,n=read_pcd(directory/'map.pcd')
    if n!=manifest.get('points'):raise ValueError('Snapshot point count mismatch')
    stamp=int(manifest['stamp_ns'])
    if stamp<=0:raise ValueError('Invalid snapshot timestamp')
    return dict(id=map_id,points=n,stamp_ns=stamp,bytes=total,
        fingerprint=hashlib.sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest())


def validate_map(root,map_id,fingerprint):
    if not isinstance(fingerprint,str) or not HASH.fullmatch(fingerprint):raise ValueError('Invalid map fingerprint')
    entry=inspect_map(root,map_id)
    if entry['fingerprint']!=fingerprint:raise ValueError('地图内容已改变，请刷新并重新选择地图。')
    return entry


def catalog(root):
    base=Path(root)/'data/maps'
    if not base.is_dir():return []
    # A filesystem-stat cache accelerates read-only listing. Start always rehashes.
    cache_path=Path(root)/'.runtime/localization-catalog.json'
    try:cache=json.loads(cache_path.read_text())
    except (OSError,ValueError):cache={}
    result=[];updated={}
    for p in sorted(base.iterdir(),key=lambda p:p.name,reverse=True)[:100]:
        if not ID.fullmatch(p.name) or p.is_symlink() or not p.is_dir():continue
        try:
            sig=[]
            for name in FILES:
                q=p/name
                if q.is_symlink():raise ValueError('symlink')
                s=q.stat();sig.append([s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns])
            old=cache.get(p.name,{})
            entry=old['entry'] if old.get('signature')==sig else inspect_map(root,p.name)
            updated[p.name]={'signature':sig,'entry':entry};result.append(entry)
        except (ValueError,KeyError,TypeError,OSError,UnicodeError):continue
    try:
        cache_path.parent.mkdir(parents=True,exist_ok=True)
        temp=cache_path.with_suffix('.tmp');temp.write_text(json.dumps(updated));temp.replace(cache_path)
    except OSError:pass
    return sorted(result,key=lambda e:e['stamp_ns'],reverse=True)
