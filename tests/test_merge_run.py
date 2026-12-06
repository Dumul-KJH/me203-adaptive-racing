import csv
import tempfile
import unittest
from pathlib import Path

from racing.logging.merge_run import merge


class MergeRunTest(unittest.TestCase):
    def test_rows_sorted_by_time_with_source(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "a.csv").write_text("t,x\n2.0,a2\n0.5,a1\n")
            (folder / "b.csv").write_text("t,y\n1.0,b1\n")
            (folder / "meta.csv").write_text("name\nno time column\n")
            out = folder / "merged.csv"
            self.assertEqual(merge(folder, out), 3)
            rows = list(csv.DictReader(open(out)))
            self.assertEqual([r["source"] for r in rows], ["a", "b", "a"])
            self.assertEqual([r["x"] or r["y"] for r in rows], ["a1", "b1", "a2"])
            self.assertEqual(merge(folder, out), 3)     # merged.csv itself is skipped


if __name__ == "__main__":
    unittest.main()
