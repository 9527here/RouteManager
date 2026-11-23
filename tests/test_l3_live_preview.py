"""跨进程实时画面必须来自同一已校验帧，且不累计训练录像。"""
import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from l3_live_preview import publish_frame, read_frame, LivePreview


class LivePreviewFrames(unittest.TestCase):
    def setUp(self):
        self.images = np.zeros((6, 36, 48, 3), dtype=np.uint8)
        self.images[0] = (180, 20, 20)
        self.images[1] = (20, 180, 20)
        self.images[2] = (20, 20, 180)
        self.images[3] = (180, 180, 20)
        self.rows = [{'env_id':i, 'task_name':f'实际任务{i}'} for i in range(6)]

    def test_four_environment_mosaic_and_metadata_are_consistent(self):
        from PIL import Image
        import io
        with tempfile.TemporaryDirectory() as directory:
            publish_frame(directory, self.images, self.rows, 1, .5)
            metadata, rgba, signature = read_frame(directory)
            self.assertEqual([row['env_id'] for row in metadata['environments']], [0,1,2,3])
            self.assertEqual(metadata['size'], [960,768])
            image = Image.frombytes('RGBA', tuple(metadata['size']), rgba)
            for i, (x,y) in enumerate([(240,180),(720,180),(240,564),(720,564)]):
                self.assertLess(np.max(abs(np.array(image.getpixel((x,y)))[:3]-self.images[i,0,0])), 4)
            self.assertIsNone(read_frame(directory, signature)[1])

    def test_changed_or_truncated_image_is_never_displayed(self):
        with tempfile.TemporaryDirectory() as directory:
            metadata = publish_frame(directory, self.images, self.rows, 1, .5)
            (Path(directory)/'preview'/metadata['image']).write_bytes(b'incomplete')
            with self.assertRaisesRegex(ValueError, '正在更新'):read_frame(directory)

    def test_preview_storage_is_bounded_and_completion_is_explicit(self):
        with tempfile.TemporaryDirectory() as directory:
            for sequence in range(1,9):publish_frame(directory, self.images, self.rows, sequence, sequence*.1)
            self.assertEqual(len(list((Path(directory)/'preview').glob('frame_*.jpg'))), 3)
            preview = LivePreview(directory, None, 6)
            preview.finish('completed')
            self.assertEqual(read_frame(directory)[0]['status'], 'completed')
            self.assertFalse((Path(directory)/'episodes.h5').exists())

    def test_invalid_image_layout_or_type_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):publish_frame(directory, self.images.astype(float), self.rows, 1, 0.)
            with self.assertRaises(ValueError):publish_frame(directory, self.images[0], self.rows, 1, 0.)


if __name__ == '__main__':
    unittest.main()
