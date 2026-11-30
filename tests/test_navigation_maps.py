import base64
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
SPEC = importlib.util.find_spec('navigation_maps')
if SPEC:
    from navigation_maps import NavigationMaps


def encoded(values):
    return base64.b64encode(bytes(values)).decode()


class NavigationMapsTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(SPEC, 'immutable navigation map store is not implemented')
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.base = self.root / 'data/maps/123-456'
        self.base.mkdir(parents=True)
        self.original = self.base / 'source.json'
        self.grid = dict(width=3, height=2, resolution=.05, origin=[-1., -2., 0.],
                         frame_id='walker_prior_map', stamp_ns=123,
                         cells_b64=encoded([100, 0, 255, 0, 100, 100]))
        self.original.write_text(json.dumps(self.grid))
        self.fingerprint = hashlib.sha256(self.original.read_bytes()).hexdigest()

        def loader(root, map_id, fingerprint):
            data = (root / 'data/maps' / map_id / 'source.json').read_bytes()
            if hashlib.sha256(data).hexdigest() != fingerprint:
                raise ValueError('base changed')
            return json.loads(data)

        self.store = NavigationMaps(self.root, base_loader=loader,
                                   grid_serializer=lambda g: json.dumps(g, sort_keys=True).encode())

    def params(self, cells=None, **overrides):
        return dict(map_id='123-456', map_fingerprint=self.fingerprint,
                    parent_revision='base', expected_head='base',
                    cells_b64=encoded([0, 0, 255, 0, 100, 100] if cells is None else cells), **overrides)

    def test_save_reload_and_row_order_preserve_source(self):
        before = self.original.read_bytes()
        request_id = str(uuid.uuid4())
        saved = self.store.save(request_id, self.params())
        self.assertEqual(saved['revision'], request_id)
        read = self.store.read('123-456', self.fingerprint, request_id)
        self.assertEqual(base64.b64decode(read['grid']['cells_b64']), bytes([0, 0, 255, 0, 100, 100]))
        self.assertEqual(read['grid']['origin'], [-1., -2., 0.])
        directory = self.root / 'data/navigation_maps/123-456' / request_id
        self.assertEqual((directory / 'map.pgm').read_bytes(), b'P5\n3 2\n255\n' + bytes([254, 0, 0, 254, 254, 205]))
        self.assertEqual(self.original.read_bytes(), before)
        self.assertEqual(self.store.catalog('123-456', self.fingerprint)['head'], request_id)
        self.assertEqual(self.store.request(request_id)['result']['revision'], request_id)

    def test_unknown_cells_and_new_obstacles_cannot_be_painted(self):
        for cells in ([0, 0, 0, 0, 100, 100], [100, 100, 255, 0, 100, 100], [0, 0, 255, 0, 99, 100]):
            with self.subTest(cells=cells), self.assertRaises(ValueError):
                self.store.save(str(uuid.uuid4()), self.params(cells))
        self.assertEqual(self.store.catalog('123-456', self.fingerprint)['head'], 'base')

    def test_restore_can_only_restore_source_cells(self):
        first = self.store.save(str(uuid.uuid4()), self.params())['revision']
        p = self.params([100, 0, 255, 0, 100, 100])
        p.update(parent_revision=first, expected_head=first)
        second = self.store.save(str(uuid.uuid4()), p)
        self.assertEqual(second['changed_cells'], 1)
        self.assertEqual(second['parent_revision'], first)

    def test_uuid_replay_is_idempotent_and_bound_to_content(self):
        key = str(uuid.uuid4()); params = self.params()
        first = self.store.save(key, params)
        self.assertEqual(self.store.save(key, params), first)
        with self.assertRaises(ValueError):
            self.store.save(key, self.params([0, 0, 255, 0, 0, 100]))
        self.assertEqual(len(self.store.catalog('123-456', self.fingerprint)['revisions']), 1)
        self.assertFalse(self.store.request(str(uuid.uuid4()))['found'])

    def test_parent_conflict_does_not_clobber_and_explicit_branch_does_not_move_head(self):
        first = self.store.save(str(uuid.uuid4()), self.params())['revision']
        with self.assertRaisesRegex(ValueError, 'conflict'):
            self.store.save(str(uuid.uuid4()), self.params([100, 0, 255, 0, 0, 100]))
        branch = self.store.save(str(uuid.uuid4()), self.params([100, 0, 255, 0, 0, 100], fork=True))
        self.assertTrue(branch['fork'])
        self.assertEqual(self.store.catalog('123-456', self.fingerprint)['head'], first)

    def test_tampered_revision_or_base_rejected(self):
        key = self.store.save(str(uuid.uuid4()), self.params())['revision']
        path = self.root / 'data/navigation_maps/123-456' / key / 'cells.bin'
        path.write_bytes(bytes([100, 0, 255, 0, 100, 100]))
        with self.assertRaises(ValueError): self.store.read('123-456', self.fingerprint, key)
        self.original.write_text('{}')
        with self.assertRaises(ValueError): self.store.read('123-456', self.fingerprint)

    def test_bad_shape_paths_fields_and_symlink_are_rejected(self):
        for update in ({'map_id':'../escape'}, {'map_fingerprint':'bad'}, {'parent_revision':'../escape'},
                       {'cells_b64':encoded([0])}, {'width':9}, {'fork':'yes'}):
            p = self.params(); p.update(update)
            with self.subTest(update=update), self.assertRaises(ValueError): self.store.save(str(uuid.uuid4()),p)
        escaped = self.root / 'outside'; escaped.mkdir()
        nav = self.root / 'data/navigation_maps'; nav.mkdir(exist_ok=True)
        (nav / '123-456').symlink_to(escaped, target_is_directory=True)
        with self.assertRaises(ValueError): self.store.save(str(uuid.uuid4()),self.params())
        self.assertEqual(list(escaped.iterdir()), [])

    def test_partial_hidden_directory_is_not_a_saved_revision(self):
        path = self.root / 'data/navigation_maps/123-456/.unfinished'
        path.mkdir(parents=True)
        (path / 'cells.bin').write_bytes(b'partial')
        self.assertEqual(self.store.catalog('123-456',self.fingerprint)['head'], 'base')
        self.assertFalse(self.store.request(str(uuid.uuid4()))['found'])


if __name__ == '__main__': unittest.main()
