"""Small source-only end-to-end and tamper tests, using temporary copies only."""

from contextlib import redirect_stdout
import csv
from fractions import Fraction
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import av
import numpy as np

from video_overlay.io import Sample, VideoWriter
from video_overlay.test_overlay import fixture
from .core import create, verify, read_json, write_json, file_entry, fixed_time, ValidationError


def make_source(path, offset=0):
    writer = None
    for i,(pts,duration) in enumerate([(0,13),(13,36),(49,6),(55,27),(82,24)]):
        image = fixture(offset) if i!=3 else np.zeros((180,320,3),np.uint8)
        sample = Sample(i,av.VideoFrame.from_ndarray(image,format='rgb24'),pts,duration,Fraction(1,600))
        writer = writer or VideoWriter(path,sample)
        writer.write(sample.frame,sample)
    writer.close()


class RecordingChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.root = Path(cls.directory.name)
        for name,offset in [('a',-35),('b',35)]:
            source = cls.root/f'{name}.mp4'
            make_source(source,offset)
            with redirect_stdout(io.StringIO()):
                create(source,cls.root/name)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def setUp(self):
        self.case = tempfile.TemporaryDirectory(dir=self.root)
        self.addCleanup(self.case.cleanup)
        self.run_dir = Path(self.case.name)/'copy'
        shutil.copytree(self.root/'a',self.run_dir)

    def csv_rows(self):
        with (self.run_dir/'commands.csv').open(newline='') as handle:
            return list(csv.reader(handle))

    def replace_csv(self, rows):
        with (self.run_dir/'commands.csv').open('w',newline='') as handle:
            csv.writer(handle,lineterminator='\n').writerows(rows)
        self.refresh('csv')

    def refresh(self, kind):
        # Rehash altered files to exercise semantic checks beyond simple integrity.
        manifest = read_json(self.run_dir/'manifest.json')
        manifest['files'][kind] = file_entry(self.run_dir/manifest['files'][kind]['name'])
        write_json(self.run_dir/'manifest.json',manifest)

    def test_roundtrip_vfr_invalid_and_source_copy(self):
        result = verify(self.run_dir)
        self.assertEqual(result['csv_rows'],5)
        self.assertEqual((self.run_dir/'original.mp4').read_bytes(),(self.root/'a.mp4').read_bytes())
        self.assertEqual(result['timing']['max_pts_error_s'],0)
        self.assertAlmostEqual(result['timing']['last_frame_duration_s'],24/600)
        self.assertAlmostEqual(result['timing']['total_presentation_s'],106/600)
        rows = self.csv_rows()
        self.assertEqual(rows[0],['time','frame','wheel','speed'])
        self.assertEqual(rows[1][0],'0.000000000')
        self.assertEqual(rows[4][2:],['','0.0'])
        self.assertEqual(read_json(self.run_dir/'manifest.json')['mode'],'recorded_analysis')
        self.assertEqual(fixed_time(Fraction(1,3)),'0.333333333')

    def test_missing_csv_row_is_rejected(self):
        rows = self.csv_rows(); del rows[2]
        self.replace_csv(rows)
        with self.assertRaisesRegex(ValidationError,'CSV frame sequence'):
            verify(self.run_dir)
        self.assertFalse(read_json(self.run_dir/'verification.json')['validated'])

    def test_duplicate_csv_row_is_rejected(self):
        rows = self.csv_rows(); rows.insert(2,rows[1])
        self.replace_csv(rows)
        with self.assertRaisesRegex(ValidationError,'CSV frame sequence'):
            verify(self.run_dir)

    def test_shifted_csv_time_is_rejected(self):
        rows = self.csv_rows(); rows[2][0]='0.025000000'
        self.replace_csv(rows)
        with self.assertRaisesRegex(ValidationError,'CSV time mismatch at frame 1'):
            verify(self.run_dir)

    def test_foreign_overlay_is_rejected_even_with_updated_hash(self):
        shutil.copyfile(self.root/'b/overlay.mp4',self.run_dir/'overlay.mp4')
        self.refresh('overlay')
        with self.assertRaisesRegex(ValidationError,'Overlay content mismatch'):
            verify(self.run_dir)

    def test_changed_command_is_rejected_even_with_updated_hash(self):
        rows = self.csv_rows(); rows[1][2]='99.9'
        self.replace_csv(rows)
        with self.assertRaisesRegex(ValidationError,'CSV command mismatch at frame 0'):
            verify(self.run_dir)

    def test_wrong_header_and_unhashed_change_are_rejected(self):
        rows = self.csv_rows(); rows[0][0]='timestamp'
        self.replace_csv(rows)
        with self.assertRaisesRegex(ValidationError,'CSV header'):
            verify(self.run_dir)
        with (self.run_dir/'commands.csv').open('a') as handle:
            handle.write('extra\n')
        with self.assertRaisesRegex(ValidationError,'Artifact hash/size mismatch'):
            verify(self.run_dir)

    def test_full_precision_ledger_cannot_disagree(self):
        path = self.run_dir/'decisions.jsonl'
        rows = [json.loads(s) for s in path.read_text().splitlines()]
        rows[0]['analysis']['speed'] += .01
        path.write_text('\n'.join(json.dumps(s) for s in rows)+'\n')
        self.refresh('decisions')
        with self.assertRaisesRegex(ValidationError,'Causal decision/source-frame ledger mismatch'):
            verify(self.run_dir)

    def test_previous_run_preserved_and_failure_marked(self):
        before = (self.run_dir/'manifest.json').read_bytes()
        with self.assertRaises(FileExistsError):
            create(self.root/'a.mp4',self.run_dir)
        self.assertEqual(before,(self.run_dir/'manifest.json').read_bytes())
        broken = Path(self.case.name)/'broken.mp4'; broken.write_bytes(b'broken video')
        failed = Path(self.case.name)/'failed'
        with self.assertRaises(Exception):
            create(broken,failed)
        self.assertEqual(read_json(failed/'manifest.json')['status'],'failed')
        self.assertFalse(read_json(failed/'failure.json')['validated'])

    def test_separate_process_cli_returns_success_only_after_checks(self):
        command = [sys.executable,'-B','-m','run_recording','verify',str(self.run_dir)]
        result = subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('VERIFIED recorded_analysis',result.stdout)
        rows = self.csv_rows(); rows.pop()
        self.replace_csv(rows)
        result = subprocess.run(command,capture_output=True,text=True)
        self.assertNotEqual(result.returncode,0)
        self.assertIn('CSV missing row for frame 4',result.stderr)


if __name__ == '__main__':
    unittest.main(verbosity=2)
