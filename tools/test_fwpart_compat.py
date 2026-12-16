"""Regression tests for the feature-by-feature comparison of a located part."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import fwpart_compat as compat


class PrefixComparison(unittest.TestCase):
    """The two kernels see the whole tree and measure the part at the rollback."""

    def setUp(self):
        """A sheet followed by a Thicken, with the earlier measurements already cached."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.cache = compat.Cache(Path(folder.name))
        self.part = ("parts", "wall.fwpart")
        features = [{"id": "sheet", "type": "surfaceExtrude"}, {"id": "solid", "type": "thicken"}]
        path = self.cache.located(*self.part)
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps({"features": features}))
        self.sheet = {"solids": {"volume": None}, "sheets": {"area": 1}}
        self.solid = {"solids": {"volume": 1}, "sheets": {"area": 0}}
        for built, measure in enumerate((self.sheet, self.solid), start=1):
            path = self.cache.earlier_prefix(*self.part, built)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps({"ok": True, "volume": measure["solids"]["volume"],
                                        "sheets": [{"meshArea": measure["sheets"]["area"]}]}))
        self.stop = {"position": len(features), "cause": "Thicken fails"}

    def compare(self, *translations, every=False):
        """Compare successive translator replies against the cached prefixes."""
        with patch.object(compat, "translate", side_effect=translations):
            return compat.diverge(self.cache, *self.part, None, every)

    def test_only_the_prefix_reaching_the_failure_stops(self):
        stopped = {"outcome": "stops", "stops": [self.stop], "measure": self.sheet}
        sheet, solid = self.compare(stopped, stopped)
        self.assertEqual(sheet["verdict"], "same 0.00%")
        self.assertEqual(solid["verdict"], "stops: Thicken fails")
        self.assertIsNone(solid["here"])
        self.assertNotIn("share", compat.described_prefix(solid, sheet))

    def test_an_earlier_difference_remains_visible_before_a_stop(self):
        later = {"outcome": "stops", "stops": [self.stop], "measure": self.solid}
        first, = self.compare(later)
        self.assertTrue(first["verdict"].startswith("differs"))
        self.assertEqual(self.compare(later, later, every=True)[-1]["verdict"], "stops: Thicken fails")

    def test_a_missing_measure_and_a_timeout_are_failures(self):
        missing = {"outcome": "stops", "stops": [self.stop], "measure": None}
        timeout = {"outcome": "timeout", "stops": [], "notes": ["timeout"], "measure": self.sheet}
        self.assertEqual(self.compare(missing)[0]["verdict"], "not measurable here")
        self.assertEqual(self.compare(timeout)[0]["verdict"], "stops: timeout")

    def test_a_sheet_becoming_a_solid_changes_two_different_quantities(self):
        sheet, solid = self.compare(*({"outcome": "complete", "stops": [], "measure": m}
                                      for m in (self.sheet, self.solid)))
        self.assertIn("share (mm²) there 1 here 1", compat.described_prefix(sheet, None))
        line = compat.described_prefix(solid, sheet)
        self.assertIn("share (mm³) there 1 here 1", line)
        self.assertIn("share (mm²) there -1 here -1", line)
