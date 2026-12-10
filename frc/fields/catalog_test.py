"""Schema and asset integrity checks for frc/fields/catalog.json."""

import json
import math
import os
import unittest

_VALID_ALLIANCE_FLIPS = frozenset({"rotate", "mirror"})
_EXPECTED_YEARS = [2026, 2025, 2024, 2023, 2022]
_EXPECTED_FLIPS = {
    2026: "rotate",
    2025: "rotate",
    2024: "mirror",
    2023: "mirror",
    2022: "rotate",
}


class FieldCatalogTest(unittest.TestCase):
    # REQ-CONTRACT-18
    def test_catalog_entries_have_valid_dimensions_assets_and_alliance_flip(
        self,
    ):
        here = os.path.dirname(os.path.abspath(__file__))
        with open(
            os.path.join(here, "catalog.json"), encoding="utf-8"
        ) as handle:
            catalog = json.load(handle)

        fields = catalog["fields"]
        self.assertEqual([entry["year"] for entry in fields], _EXPECTED_YEARS)
        for entry in fields:
            year = entry["year"]
            self.assertIn(entry["alliance_flip"], _VALID_ALLIANCE_FLIPS)
            self.assertEqual(entry["alliance_flip"], _EXPECTED_FLIPS[year])
            self.assertTrue(os.path.isfile(os.path.join(here, entry["file"])))
            for key in ("width_px", "height_px", "pixels_per_m"):
                value = entry[key]
                self.assertTrue(math.isfinite(value) and value > 0)
            margin_m = entry["margin_m"]
            self.assertTrue(math.isfinite(margin_m) and margin_m >= 0.0)
            length_m = entry["width_px"] / entry["pixels_per_m"] - 2 * margin_m
            width_m = entry["height_px"] / entry["pixels_per_m"] - 2 * margin_m
            self.assertGreater(length_m, 10.0)
            self.assertGreater(width_m, 5.0)


if __name__ == "__main__":
    unittest.main()
