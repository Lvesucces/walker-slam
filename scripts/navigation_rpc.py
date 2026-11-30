#!/usr/bin/env python3
"""Fixed JSON stdin entrypoint; never accepts paths, topic names or shell fragments."""
import json
import math
from pathlib import Path
import sys

from localization_maps import catalog
from navigation_maps import NavigationMaps, identity, revision_id

ROOT = Path('/mnt/walker-slam')
MARKER = 'WALKER_NAVIGATION_JSON='
MAX_REQUEST = 2 * 1024 * 1024
READS = frozenset(('list', 'revisions', 'read', 'query', 'status', 'readiness'))
ACTIONS = READS | frozenset(('save', 'select', 'observe', 'goal', 'plan', 'start', 'pause', 'stop'))


def validate_rpc(action, request_id, parameters):
    revision_id(request_id, False)
    if action not in ACTIONS or not isinstance(parameters, dict):
        raise ValueError('Unknown navigation action or parameters')
    p = parameters
    if action in ('list','status','readiness','plan','start','pause','stop'):
        if p: raise ValueError('Unexpected action parameters')
    elif action == 'query':
        if set(p) != {'id'}: raise ValueError('Invalid query fields')
        revision_id(p['id'],False)
    else:
        fields = {'map_id','map_fingerprint'}
        if action in ('read','select','observe'): fields |= {'revision'}
        if action=='observe':fields |= {'session_id','generation'}
        if action == 'save': fields |= {'parent_revision','expected_head','cells_b64'}
        if action == 'goal': fields |= {'revision','x','y','yaw'}
        optional={'fork'} if action=='save' else {'resume'} if action=='observe' else set()
        if set(p) != fields and not (optional and set(p)==fields|optional):
            raise ValueError('Invalid navigation fields')
        if action=='observe' and type(p.get('resume',False)) is not bool:raise ValueError('Invalid observation resume flag')
        if action=='observe':
            revision_id(p['session_id'],False)
            if type(p['generation']) is not int or not 0<=p['generation']<1000000:raise ValueError('Invalid localization generation')
        identity(p['map_id'],p['map_fingerprint'])
        for name in ('revision','parent_revision','expected_head'):
            if name in p: revision_id(p[name])
        if action == 'save':
            if not isinstance(p['cells_b64'],str) or len(p['cells_b64'])>853336 or type(p.get('fork',False)) is not bool:
                raise ValueError('Invalid map payload')
        if action == 'goal':
            if any(type(p[k]) not in (int,float) or not math.isfinite(p[k]) or abs(p[k])>=1e6 for k in ('x','y','yaw')) or abs(p['yaw'])>math.pi:
                raise ValueError('Invalid goal pose')
    return dict(p)


def dispatch(action, request_id, parameters, root=ROOT):
    p = validate_rpc(action,request_id,parameters)
    store = NavigationMaps(root)
    if action == 'readiness':
        from motion_readiness import inspect
        result = dict(readiness=inspect(root))
    elif action == 'list': result = dict(maps=catalog(root))
    elif action == 'revisions': result = store.catalog(p['map_id'],p['map_fingerprint'])
    elif action == 'read': result = store.read(p['map_id'],p['map_fingerprint'],p['revision'])
    elif action == 'save': result = store.save(request_id,p)
    elif action == 'query':
        result = store.request(p['id'])
        if not result['found']:
            try:
                from navigation_runtime import query
                result = query(root,p['id'])
            except ImportError:
                pass
    else:
        from navigation_runtime import control
        result = control(action,request_id,p,root=root)
    return dict(ok=True,result=result)


def main():
    try:
        data = sys.stdin.buffer.read(MAX_REQUEST+1)
        if not 0 < len(data) <= MAX_REQUEST: raise ValueError('Navigation request exceeds limit')
        body = json.loads(data, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Nonfinite JSON')))
        if not isinstance(body,dict) or set(body)!={'action','request_id','parameters'}: raise ValueError('Invalid RPC envelope')
        reply = dispatch(**body)
    except (ValueError, OSError, KeyError, TypeError, ImportError, RuntimeError) as exc:
        reply = dict(ok=False,code=getattr(exc,'code','invalid_request'),message=str(exc)[:600])
    print(MARKER + json.dumps(reply,ensure_ascii=False,allow_nan=False),flush=True)


if __name__=='__main__':main()
