"""Immutable, bounded navigation revisions. Original localization maps are read-only."""
import base64
import binascii
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import time
import uuid

from localization_maps import ID, HASH

MAX_CELLS = 800 * 800
MAX_REVISIONS = 128
MAX_BASES = 100
FILES = ('cells.bin', 'map.pgm', 'map.yaml', 'grid_map.cdr', 'changes.bin')


class MapError(ValueError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def digest(data):
    return hashlib.sha256(data).hexdigest()


def revision_id(value, allow_base=True):
    if allow_base and value == 'base':
        return value
    if not isinstance(value, str) or str(uuid.UUID(value)) != value:
        raise ValueError('Invalid revision/request UUID')
    return value


def identity(map_id, fingerprint):
    if not isinstance(map_id, str) or not ID.fullmatch(map_id) or not isinstance(fingerprint, str) or not HASH.fullmatch(fingerprint):
        raise ValueError('Invalid base map identity')


def cells_decode(value, count):
    if not isinstance(value, str) or len(value) > (MAX_CELLS + 2) // 3 * 4:
        raise ValueError('Grid payload exceeds limit')
    try:
        data = base64.b64decode(value, validate=True)
    except (ValueError, binascii.Error) as exc:
        raise ValueError('Invalid grid encoding') from exc
    if len(data) != count or any(v not in (0, 100, 255) for v in data):
        raise ValueError('Invalid grid shape or occupancy')
    return data


def validate_grid(grid):
    if not isinstance(grid, dict) or set(grid) != {'width', 'height', 'resolution', 'origin', 'frame_id', 'stamp_ns', 'cells_b64'}:
        raise ValueError('Invalid grid fields')
    w, h = grid['width'], grid['height']
    if type(w) is not int or type(h) is not int or not 0 < w <= 800 or not 0 < h <= 800:
        raise ValueError('Grid dimensions exceed limits')
    resolution = grid['resolution']
    origin = grid['origin']
    if isinstance(resolution, bool) or not isinstance(resolution, (int, float)) or not math.isfinite(resolution) or not 0 < resolution <= 1:
        raise ValueError('Invalid resolution')
    if not isinstance(origin, list) or len(origin) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) >= 1e6 for v in origin) or origin[2] != 0:
        raise ValueError('Unsupported grid origin')
    if grid['frame_id'] != 'walker_prior_map' or type(grid['stamp_ns']) is not int or grid['stamp_ns'] <= 0:
        raise ValueError('Invalid grid frame or stamp')
    return cells_decode(grid['cells_b64'], w * h)


def pgm(grid, cells):
    w, h = grid['width'], grid['height']
    table = bytes(205 if i == 255 else 0 if i == 100 else 254 for i in range(256))
    pixels = b''.join(cells[y*w:(y+1)*w].translate(table) for y in range(h-1, -1, -1))
    return f'P5\n{w} {h}\n255\n'.encode() + pixels


def ros_grid(grid):
    from array import array
    from nav_msgs.msg import OccupancyGrid
    msg = OccupancyGrid()
    msg.header.frame_id = grid['frame_id']
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(grid['stamp_ns'], 10**9)
    msg.info.map_load_time = msg.header.stamp
    msg.info.width, msg.info.height = grid['width'], grid['height']
    msg.info.resolution = float(grid['resolution'])
    msg.info.origin.position.x, msg.info.origin.position.y, msg.info.origin.position.z = map(float, grid['origin'])
    msg.info.origin.orientation.w = 1.
    msg.data = array('b', (v if v != 255 else -1 for v in validate_grid(grid)))
    return msg


def serialize_grid(grid):
    from rclpy.serialization import serialize_message
    return serialize_message(ros_grid(grid))


def load_base(root, map_id, fingerprint):
    sys.path.insert(0, str(root / 'src/walker_localization'))
    from walker_localization.ros_support import load_reference
    _, _, msg, _ = load_reference(root, map_id, fingerprint)
    return dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                origin=[msg.info.origin.position.x, msg.info.origin.position.y, 0.],
                frame_id='walker_prior_map', stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                cells_b64=base64.b64encode(bytes(v & 255 for v in msg.data)).decode())


class NavigationMaps:
    def __init__(self, root, base_loader=None, grid_serializer=None):
        self.root = Path(root).resolve()
        self.storage = self.root / 'data/navigation_maps'
        self.base_loader = base_loader or load_base
        self.grid_serializer = grid_serializer or serialize_grid

    def _safe(self, path):
        path = Path(path)
        relative = path.relative_to(self.root)
        current = self.root
        for part in relative.parts:
            current = current / part
            if current.is_symlink():
                raise ValueError('Navigation path contains a symlink')
        if not path.resolve().is_relative_to(self.root):
            raise ValueError('Navigation path outside workspace')
        return path

    def _base(self, map_id, fingerprint):
        identity(map_id, fingerprint)
        self._safe(self.storage / map_id)
        grid = self.base_loader(self.root, map_id, fingerprint)
        cells = validate_grid(grid)
        return dict(base_map_id=map_id, base_fingerprint=fingerprint, revision='base',
                    parent_revision=None, content_hash=digest(canonical(grid)), grid=grid,
                    changed_cells=0, fork=False, sequence=0, created_at=0)

    def _manifest(self, directory):
        self._safe(directory)
        path = self._safe(directory / 'manifest.json')
        if not path.is_file() or not 0 < path.stat().st_size <= 16384:
            raise ValueError('Invalid revision manifest')
        m = json.loads(path.read_bytes())
        revision_id(m['revision'], False)
        revision_id(m['parent_revision'])
        identity(m['base_map_id'], m['base_fingerprint'])
        if m['schema'] != 1 or m['revision'] != directory.name or m['base_map_id'] != directory.parent.name or set(m['files']) != set(FILES):
            raise ValueError('Revision identity/file mismatch')
        if type(m['sequence']) is not int or m['sequence'] < 0 or type(m['fork']) is not bool or not HASH.fullmatch(m['request_hash']):
            raise ValueError('Invalid revision metadata')
        return m

    def _manifests(self, map_id):
        directory = self._safe(self.storage / map_id)
        if not directory.exists():
            return []
        out = []
        for p in directory.iterdir():
            if p.name.startswith('.'):
                continue
            revision_id(p.name, False)
            out.append(self._manifest(p))
            if len(out) > MAX_REVISIONS:
                raise ValueError('Revision limit exceeded')
        return out

    @staticmethod
    def _public(manifest):
        return {k: manifest[k] for k in ('base_map_id', 'base_fingerprint', 'revision',
                'parent_revision', 'content_hash', 'created_at', 'changed_cells', 'fork', 'sequence')}

    def catalog(self, map_id, fingerprint):
        self._base(map_id, fingerprint)
        manifests = self._manifests(map_id)
        if any(m['base_fingerprint'] != fingerprint for m in manifests):
            raise ValueError('Base map fingerprint changed')
        main = [m for m in manifests if not m['fork']]
        head = max(main, key=lambda m: m['sequence'])['revision'] if main else 'base'
        return dict(head=head, revisions=[self._public(m) for m in sorted(manifests, key=lambda m:m['created_at'], reverse=True)])

    def read(self, map_id, fingerprint, revision='base'):
        revision_id(revision)
        base = self._base(map_id, fingerprint)
        if revision == 'base':
            return base
        directory = self._safe(self.storage / map_id / revision)
        m = self._manifest(directory)
        if m['base_fingerprint'] != fingerprint:
            raise ValueError('Base fingerprint mismatch')
        data = {}
        for name in FILES:
            path = self._safe(directory / name)
            if not path.is_file() or path.stat().st_size > 8*1024*1024:
                raise ValueError('Invalid revision file')
            data[name] = path.read_bytes()
            if digest(data[name]) != m['files'][name]:
                raise ValueError('Revision checksum mismatch: ' + name)
        grid = dict(m['grid'], cells_b64=base64.b64encode(data['cells.bin']).decode())
        validate_grid(grid)
        if {k:v for k,v in grid.items() if k!='cells_b64'} != {k:v for k,v in base['grid'].items() if k!='cells_b64'} or digest(canonical(grid)) != m['content_hash'] or data['map.pgm'] != pgm(grid, data['cells.bin']):
            raise ValueError('Revision geometry/content mismatch')
        return dict(self._public(m), grid=grid)

    def _lookup(self, request_id):
        revision_id(request_id, False)
        self._safe(self.storage)
        if not self.storage.exists():
            return None
        bases = list(self.storage.iterdir())
        if len(bases) > MAX_BASES:
            raise ValueError('Navigation base-map limit exceeded')
        for directory in bases:
            if not ID.fullmatch(directory.name):
                raise ValueError('Unexpected navigation map directory')
            path = self._safe(directory / request_id)
            if path.exists():
                return self._manifest(path)
        return None

    def request(self, request_id):
        manifest = self._lookup(request_id)
        if manifest:
            # A directory rename is the commit; no second mutable index is required.
            self.read(manifest['base_map_id'], manifest['base_fingerprint'], request_id)
        return dict(found=manifest is not None, request_id=request_id,
                    result=self._public(manifest) if manifest else None)

    def save(self, request_id, parameters):
        revision_id(request_id, False)
        required = {'map_id','map_fingerprint','parent_revision','expected_head','cells_b64'}
        if not isinstance(parameters, dict) or set(parameters) not in (required, required | {'fork'}):
            raise ValueError('Invalid save fields')
        p = dict(parameters); p.setdefault('fork', False)
        if type(p['fork']) is not bool:
            raise ValueError('Invalid fork flag')
        identity(p['map_id'], p['map_fingerprint'])
        revision_id(p['parent_revision']); revision_id(p['expected_head'])
        request_hash = digest(canonical(p))
        lockpath = self._safe(self.root / '.runtime/navigation-maps.lock')
        lockpath.parent.mkdir(parents=True, exist_ok=True)
        with lockpath.open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            existing = self._lookup(request_id)
            if existing:
                if existing['request_hash'] != request_hash:
                    raise MapError('request_conflict', 'Request UUID already used for different content')
                return self.request(request_id)['result']
            base = self._base(p['map_id'], p['map_fingerprint'])
            parent = self.read(p['map_id'], p['map_fingerprint'], p['parent_revision'])
            listing = self.catalog(p['map_id'], p['map_fingerprint'])
            if not p['fork'] and listing['head'] != p['expected_head']:
                raise MapError('revision_conflict', 'Revision conflict: refresh or explicitly save a branch')
            if len(listing['revisions']) >= MAX_REVISIONS:
                raise MapError('quota', 'Navigation revision limit reached')
            cells = cells_decode(p['cells_b64'], base['grid']['width'] * base['grid']['height'])
            original = validate_grid(base['grid']); previous = validate_grid(parent['grid'])
            if any((old == 255 and new != 255) or (old == 0 and new != 0) or (old == 100 and new not in (0,100)) for old,new in zip(original,cells)):
                raise ValueError('Only source occupied cells may be erased or restored; unknown is preserved')
            grid = dict(base['grid'], cells_b64=p['cells_b64'])
            changes = b''.join(struct.pack('<IBB',i,a,b) for i,(a,b) in enumerate(zip(previous,cells)) if a != b)
            files = {'cells.bin':cells, 'map.pgm':pgm(grid,cells), 'grid_map.cdr':self.grid_serializer(grid),
                     'map.yaml':('image: map.pgm\nresolution: '+str(grid['resolution'])+'\norigin: '+json.dumps(grid['origin'])+'\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n').encode(),
                     'changes.bin':changes}
            sequence = 0 if p['fork'] else max([m['sequence'] for m in listing['revisions']] + [0]) + 1
            manifest = dict(schema=1, base_map_id=p['map_id'], base_fingerprint=p['map_fingerprint'],
                revision=request_id, parent_revision=p['parent_revision'], expected_head=p['expected_head'],
                fork=p['fork'], sequence=sequence, created_at=time.time(), changed_cells=len(changes)//6,
                request_hash=request_hash, content_hash=digest(canonical(grid)),
                grid={k:v for k,v in grid.items() if k!='cells_b64'},
                files={name:digest(data) for name,data in files.items()},
                coverage='historical_grid_only', height_profile=None, changes_format='uint32_le_index,uint8_before,uint8_after')
            directory = self._safe(self.storage / p['map_id'])
            if not directory.exists() and self.storage.exists() and len(list(self.storage.iterdir())) >= MAX_BASES:
                raise MapError('quota', 'Navigation base-map limit reached')
            directory.mkdir(parents=True, exist_ok=True)
            temporary = Path(tempfile.mkdtemp(prefix='.save-', dir=directory))
            try:
                for name,data in dict(files, **{'manifest.json':canonical(manifest)}).items():
                    with (temporary/name).open('wb') as f:
                        f.write(data); f.flush(); os.fsync(f.fileno())
                os.rename(temporary, directory / request_id)
                fd = os.open(directory, os.O_RDONLY)
                try: os.fsync(fd)
                finally: os.close(fd)
            finally:
                if temporary.exists(): shutil.rmtree(temporary)
            return self._public(manifest)
