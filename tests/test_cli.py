"""Small replay with an exactly known sampling window and simulated dropouts."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree

from robot_sensor_fusion.__main__ import main


class CLI(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        (self.root/'aligned.csv').write_text(
            't_ns,left_rad,right_rad,x_m,y_m,yaw_rad\n'
            '0,0,0,0,0,0\n20000000,.1,.1,.0033,0,0\n40000000,.2,.2,.0066,0,0\n',
            encoding='utf-8')
        (self.root/'imu.csv').write_text('t_ns,wz_rad_s\n' + ''.join(
            f'{t*1000000},.02\n' for t in range(0, 45, 5)), encoding='utf-8')

    def invoke(self, *args, invalid=False):
        out = StringIO()
        with redirect_stdout(out), redirect_stderr(StringIO()):
            argv = [str(self.root), *args]
            if invalid:
                with self.assertRaises(SystemExit) as err:
                    main(argv)
                self.assertEqual(err.exception.code, 2)
                self.assertEqual(out.getvalue(), '')
                return
            main(argv)
        return json.loads(out.getvalue())

    def test_dropout_open_left_closed_right(self):
        report = self.invoke('--drop', '.02', '.04')
        self.assertEqual(report['removed_gyro_rows'], 4)
        self.assertEqual(report['coverage']['fraction'], .5)
        self.assertEqual(report['coverage']['used_samples'], 4)
        self.assertEqual(report['gyro']['endpoint']['t_ns'], 40_000_000)
        self.assertAlmostEqual(report['gyro']['endpoint']['yaw_rad'], .0004)

    def test_total_loss_matches_wheel_only(self):
        result = self.invoke('--drop', '0', '.04', '--track-m', '.2')
        self.assertEqual(result['config']['track_m'], .2)
        self.assertEqual(result['coverage']['fallback_intervals'], 2)
        self.assertEqual(result['wheel'], result['ekf'])
        self.assertEqual(result['wheel'], result['gyro'])

    def test_bad_windows_and_config(self):
        for a, b in ((-.1, .1), (0, 'nan'), (0, 'inf'), (0, .041), (.03, .02), (0, 1e-12)):
            self.invoke('--drop', str(a), str(b), invalid=True)
        self.invoke('--radius-m', '-.1', invalid=True)
        self.invoke('--gyro-std-rad-s', 'inf', invalid=True)

    def test_new_svg_only(self):
        svg = self.root/'view.svg'
        self.invoke('--svg', str(svg), '--drop', '0', '.02')
        self.assertEqual(ElementTree.parse(svg).getroot().tag, '{http://www.w3.org/2000/svg}svg')
        original = svg.read_bytes()
        self.invoke('--svg', str(svg), invalid=True)
        self.assertEqual(svg.read_bytes(), original)
        self.invoke('--svg', str(self.root/'wrong.csv'), invalid=True)
