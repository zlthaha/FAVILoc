import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from vpr_loose_retrieval.dino.database import DESCRIPTOR_FORMAT, load_bundle, sha256, tile_order_sha256


class DatabaseIntegrityTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.records = []
        for i in range(2):
            name = '@test{}@108.1@34.1@120'.format(i)
            Image.new('RGB', (8, 8)).save(self.root / (name+'.png'))
            self.records.append(dict(tile_id=name, image_file=name+'.png'))
        self.manifest = dict(schema_version=2, descriptor_format=DESCRIPTOR_FORMAT,
            database_id='test', encoder_id='a'*64, tiles=self.records, tile_count=2,
            tile_order_sha256=tile_order_sha256(self.records))
        rng = np.random.default_rng(42)
        for key, shape in [('centers', (32,384)), ('descriptors', (2,12288))]:
            path = self.root / (key+'.npy')
            np.save(path, rng.standard_normal(shape).astype(np.float32))
            self.manifest[key] = dict(file=path.name, sha256=sha256(path))
        self.path = self.root / 'database_manifest.json'

    def load(self):
        self.path.write_text(json.dumps(self.manifest))
        return load_bundle(self.path, 'test')

    def test_matrix_rows_follow_manifest_order(self):
        _, records, _, arrays = self.load()
        self.assertEqual([r['tile_id'] for r in records], [r['tile_id'] for r in self.records])
        self.assertEqual(arrays['descriptors'].shape, (2,12288))

    def test_rejects_changed_tile_order(self):
        self.manifest['tiles'] = list(reversed(self.records))
        with self.assertRaisesRegex(ValueError, 'row order'):
            self.load()

    def test_schema2_does_not_require_source_map_images_at_runtime(self):
        for record in self.records:
            (self.root / record['image_file']).unlink()
        _, records, _, arrays = self.load()
        self.assertEqual(len(records),2)
        self.assertEqual(arrays['descriptors'].shape[0],2)

    def test_rejects_changed_descriptor_content(self):
        with (self.root / 'descriptors.npy').open('ab') as stream:
            stream.write(b'changed')
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            self.load()

    def test_rejects_encoder_without_identity(self):
        self.manifest['encoder_id'] = ''
        with self.assertRaisesRegex(ValueError, 'encoder identity'):
            self.load()

    def test_rejects_retired_descriptor_format(self):
        self.manifest['descriptor_format'] = 'legacy'
        with self.assertRaisesRegex(ValueError, 'rebuild descriptors'):
            self.load()


if __name__ == '__main__':
    unittest.main()
