"""Unit tests: spec, layout solver, geometry, codecs. Fast, no network."""

import copy
import math
import os
import tempfile
import tomllib
import unittest

from helpers import EXAMPLE, needs_numpy

from tgen import spec as specmod


class SpecTests(unittest.TestCase):
    def test_example_resolves(self):
        r = specmod.resolve(specmod.load_file(EXAMPLE))
        self.assertEqual(r["track"]["id"], "valle_verde")
        self.assertEqual(r["quality"]["preset"], "standard")
        self.assertGreaterEqual(r["layout"]["main_straight_m"], r["layout"]["main_straight_min_m"])

    def test_schema_rejects_unknown_and_bad_values(self):
        raw = specmod.load_file(EXAMPLE)
        bad = copy.deepcopy(raw)
        bad["layout"]["wiggle"] = 3
        bad["layout"]["corners"][0]["radius_m"] = 2
        with self.assertRaises(specmod.SpecError) as e:
            specmod.resolve(bad)
        paths = [p for p, _ in e.exception.problems]
        self.assertIn("/layout/wiggle", paths)
        self.assertIn("/layout/corners/0/radius_m", paths)

    def test_too_short_for_grid_and_pits(self):
        with self.assertRaises(specmod.SpecError):
            specmod.resolve({"spec_version": "1.0", "track": {"name": "Tiny"},
                             "layout": {"target_length_m": 600, "corner_count": 4}, "pit_lane": {"boxes": 40}})

    def test_templates_listed(self):
        self.assertEqual(set(specmod.templates()), {"club", "national", "gp", "oval"})


@needs_numpy
class LayoutTests(unittest.TestCase):
    def test_templates_close_at_target_length(self):
        from tgen import geom, layout
        import numpy as np
        for tpl in specmod.templates():
            for seed in (1, 2):
                r = specmod.resolve({"spec_version": "1.0", "template": tpl, "seed": seed, "track": {"name": tpl}})
                cl = layout.centreline(r, 1.0)
                with self.subTest(tpl=tpl, seed=seed):
                    self.assertAlmostEqual(cl["length"], r["layout"]["target_length_m"], delta=0.5)
                    self.assertLess(cl["attempts"][-1]["closure_error_m"], 1e-6)
                    P = np.column_stack([cl["x"], cl["y"], np.zeros(cl["n"])])
                    _, _, h, _, _ = geom.frames(P)
                    self.assertAlmostEqual(abs(geom.turning_number(h)), 1.0, delta=0.01)
                    self.assertEqual(geom.turning_number(h) < 0, r["layout"]["direction"] == "clockwise")
                    self.assertGreaterEqual(cl["attempts"][-1]["min_clearance_m"], cl["min_separation_m"])

    def test_curvature_is_continuous(self):
        from tgen import layout
        import numpy as np
        r = specmod.resolve(specmod.load_file(EXAMPLE))
        cl = layout.centreline(r, 0.5)
        dk = np.abs(np.diff(cl["kappa"])) / 0.5
        self.assertLess(dk.max(), 0.02, "clothoids keep curvature continuous")

    def test_impossible_layout_explains(self):
        from tgen import layout
        r = specmod.resolve({"spec_version": "1.0", "template": "oval", "track": {"name": "o"}, "layout": {"target_length_m": 1500}})
        with self.assertRaises(layout.LayoutError) as e:
            layout.centreline(r, 1.0)
        self.assertIn("corners alone", str(e.exception))


@needs_numpy
class GeometryTests(unittest.TestCase):
    def test_catmull_rom_circle(self):
        import numpy as np
        from tgen import geom
        a = np.linspace(0, 2 * np.pi, 40, endpoint=False)
        K = np.column_stack([100 * np.cos(a), 100 * np.sin(a), np.zeros_like(a)])
        _, length = geom.catmull_rom_closed(K, 1.0)
        self.assertAlmostEqual(length, 2 * np.pi * 100, delta=0.5)

    def test_utm_round_trip(self):
        from tgen import geom
        E, N, z = geom.latlon_to_utm(50.4369, 5.9701)
        lat, lon = geom.utm_to_latlon(E, N, z)
        self.assertEqual(z, 31)
        self.assertAlmostEqual(float(lat), 50.4369, places=7)
        self.assertAlmostEqual(float(lon), 5.9701, places=7)

    def test_osgb_matches_track_import(self):
        """The library's WGS84 location of Brands Hatch Indy and the
        National Grid origin track-import wrote agree within a metre."""
        from tgen import geom
        E, N = geom.latlon_to_osgb(51.36023, 0.26009)
        self.assertLess(math.hypot(float(E) - 557450.4, float(N) - 164775.6), 1.5)

    def test_segments_cross_once_at_a_vertex(self):
        from tgen import geom
        line = ((0.0, -1.0), (0.0, 1.0))
        # A polyline passing through the line at a shared vertex.
        self.assertTrue(geom.segments_intersect((-1, 0), (0, 0), *line) != geom.segments_intersect((0, 0), (1, 0), *line))

    def test_png_round_trip(self):
        import numpy as np
        from tgen import png
        img = (np.random.default_rng(1).random((17, 23, 3)) * 255).astype(np.uint8)
        self.assertTrue((png.decode(png.encode(img)) == img).all())

    def test_glb_round_trip(self):
        import numpy as np
        from tgen import gltf, mesh
        b = mesh.box([10.0, 20.0, 1.0], (4.0, 2.0, 3.0), 0.3, "concrete", "b")
        w = gltf.Writer()
        mi = w.mesh([b], np.array([10.0, 20.0, 0.0]), "box")
        w.node("box", mesh=mi, origin=(10.0, 20.0, 0.0))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "b.glb")
            w.write(p)
            _, prims = gltf.primitives(p)
            back = gltf.from_gltf(prims[0]["positions"])
            self.assertLess(np.abs(np.sort(back, axis=0) - np.sort(b.positions, axis=0)).max(), 1e-4)
            self.assertEqual(prims[0]["material"], "concrete")
            self.assertTrue(gltf.inspect(p)["ok"])

    def test_obj_round_trip(self):
        import numpy as np
        from tgen import mesh, obj
        b = mesh.box([0.0, 0.0, 0.0], (2.0, 2.0, 2.0), 0.0, "kerb", "k")
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "b.obj")
            obj.write(p, [b])
            parts = obj.read(p)
            self.assertEqual(parts[0]["material"], "kerb")
            self.assertEqual(len(parts[0]["indices"]), b.triangles)
            self.assertAlmostEqual(float(np.abs(parts[0]["positions"]).max()), 2.0, places=3)

    def test_geotiff_reader_on_track_import_raster(self):
        from helpers import spa_raw
        from tgen import geotiff
        raw = spa_raw()
        if not raw:
            self.skipTest("no data/raw/spa")
        r = geotiff.read(os.path.join(raw, "dtm_2m.tif"))
        self.assertEqual(r.pixel, (2.0, 2.0))
        self.assertEqual(r.epsg, 32631)
        z = r.sample(r.origin[0] + 1000, r.origin[1] - 1000)
        self.assertTrue(300 < float(z) < 600, "Spa's ground is 300-600 m up")


class CatalogueTests(unittest.TestCase):
    def test_every_source_has_licence_and_access(self):
        from tgen import catalog
        for s in catalog.SOURCES + catalog.GLOBAL:
            with self.subTest(s["id"]):
                for k in ("provider", "type", "license", "access", "redistribute" if s["id"] not in ("nominatim",) else "license"):
                    self.assertTrue(s.get(k), k)
                self.assertIn(s["access"], ("track_import", "tgen", "manual", "reference"))

    def test_commercial_and_viewing_only_sources_are_reference_only(self):
        from tgen import catalog
        bad = {s["id"]: s for s in catalog.SOURCES}
        for sid in ("sim_assets", "esri_world_imagery"):
            self.assertEqual(bad[sid]["access"], "reference")
            self.assertTrue(bad[sid]["redistribute"].startswith("NO"))

    def test_location_ranking(self):
        from tgen import catalog
        ids = [s["id"] for s in catalog.for_location(50.437, 5.970, "BE")]
        self.assertEqual(ids[0], "wallonia_mnt")
        ids = [s["id"] for s in catalog.for_location(36.58, -121.75, "US")]
        self.assertIn("usgs_3dep", ids)
        self.assertNotIn("wallonia_mnt", ids)

    def test_recipe_draft_and_curated_match(self):
        from tgen import discover
        cur = discover.curated_recipe("Spa-Francorchamps")
        if cur is None:
            self.skipTest("not in the apex-sim repository")
        self.assertTrue(cur.endswith("spa.toml"))
        with tempfile.TemporaryDirectory() as d:
            src = next(s for s in __import__("tgen.catalog", fromlist=["x"]).SOURCES if s["id"] == "wallonia_mnt")
            p = discover.draft_recipe("Test Ring", [50.0, 5.0, 50.01, 5.02], src, 123, d)
            with open(p, "rb") as f:
                rec = tomllib.load(f)
            self.assertEqual(rec["terrain"], "wallonia_mnt")
            self.assertEqual(rec["start_node"], 123)


if __name__ == "__main__":
    unittest.main()
