import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from plot_telemetry import extract_data

class TelemetryTests(unittest.TestCase):
    def test_original_log(self):
        data = extract_data(Path(__file__).resolve().parents[1] / 'data/raw/aircraft-telemetry.txt')
        self.assertEqual(len(data['T']), 6419)
        self.assertAlmostEqual(data['T'][0], 0.02)
        self.assertAlmostEqual(data['T'][-1], 128.38)
        self.assertAlmostEqual(data['y'][0], 350.0001636483473)

    def test_invalid_record(self):
        with tempfile.TemporaryDirectory() as tmp:
            file = Path(tmp) / 'invalid.txt'
            file.write_text('1\n2\n3\n4\nbad\n')
            with self.assertRaises(ValueError):
                extract_data(file)

if __name__ == '__main__':
    unittest.main()
