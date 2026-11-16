"""Pipeline tests: the CLI end to end, as an agent runs it.

One draft build of the example is shared by most tests (setUpClass).
Tests that need cargo/apex-sim, the raw Spa data or the network skip
without them.
"""

import json
import os
import shutil
import tomllib
import unittest

from helpers import EXAMPLE, cleanup, have_cargo, needs_numpy, run, spa_raw, tmpdir


@needs_numpy
class FictionalBuild(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tmpdir("tg_fict_")
        cls.work = os.path.join(cls.dir, "vv")
        cls.code, cls.out, cls.err = run("generate", EXAMPLE, "--quality", "draft", "--out", cls.work)

    @classmethod
    def tearDownClass(cls):
        cleanup(cls.dir)

    def p(self, *parts):
        return os.path.join(self.work, *parts)

    def test_build_passes_its_gate(self):
        self.assertEqual(self.code, 0, self.out.get("validation") or self.err[-2000:])
        self.assertTrue(self.out["validation"]["ok"])
        self.assertEqual(self.out["validation"]["counts"]["fail"], 0)

    def test_outputs_exist(self):
        for f in ("track.json", "terrain/heightfield.f32", "physics/road_surface.apxsurf", "physics/valle_verde_collision.glb",
                  "physics/surfaces.json", "visual/valle_verde_lod0.glb", "visual/valle_verde_lod1.glb", "visual/valle_verde_lod2.glb",
                  "visual/streaming.json", "meta/racing.json", "meta/ai.json", "sim/valle_verde.toml", "sim/valle_verde.height",
                  "sim/valle_verde.scenery.toml", "renders/contact_sheet.png", "renders/plan.png", "validation/report.md",
                  "report/quality.json", "report/provenance.json"):
            with self.subTest(f):
                self.assertTrue(os.path.isfile(self.p(*f.split("/"))), f)

    def test_physics_and_visual_are_separate(self):
        from tgen import gltf, surface
        h, secs = surface.read(self.p("physics", "road_surface.apxsurf"))
        lap = secs[0]["positions"]
        tris = [gltf.inspect(self.p("visual", f"valle_verde_lod{k}.glb"))["triangles_static"] for k in range(3)]
        self.assertGreater(tris[0], tris[1])
        self.assertGreater(tris[1], tris[2])
        # The physics grid is finer along the lap than the visual road.
        self.assertGreater(lap.shape[0], 4000 / 2.0 * 0.9)
        self.assertIn("kerb", h["materials"])

    def test_glb_reopens_with_materials_and_tiles(self):
        _, info, _ = run("inspect", self.p("visual", "valle_verde_lod0.glb"))
        self.assertTrue(info["ok"])
        self.assertIn("asphalt", info["materials"])
        self.assertIn("kerb", info["materials"])
        self.assertIn("EXT_mesh_gpu_instancing", info["extensions_used"])
        with open(self.p("visual", "streaming.json")) as f:
            st = json.load(f)
        self.assertGreater(len(st["lods"][0]["tiles"]), 4)

    def test_sim_files_are_valid(self):
        with open(self.p("sim", "valle_verde.toml"), "rb") as f:
            d = tomllib.load(f)
        self.assertGreater(len(d["points"]), 500)
        self.assertIn("pit_lane", d)
        hm = d["heightmap"]
        import numpy as np
        z = np.fromfile(self.p("sim", hm["file"]), "<i2").reshape(hm["rows"], hm["cols"])
        self.assertTrue((z[0] == 0).all() and (z[-1] == 0).all() and (z[:, 0] == 0).all() and (z[:, -1] == 0).all(),
                        "apex-sim needs a zero border")
        self.assertGreaterEqual(int(z.min()), 0, "nothing below z = 0")

    def test_provenance_is_procedural_and_honest(self):
        with open(self.p("report", "quality.json")) as f:
            q = json.load(f)
        self.assertEqual(q["kind"], "fictional")
        self.assertFalse(q["laser_scanned_surface"])
        self.assertIn("layout", q["by_class"]["procedural"])
        self.assertNotIn("survey", q["by_class"])

    def test_incremental_rebuild_skips(self):
        code, out, err = run("generate", EXAMPLE, "--quality", "draft", "--out", self.work, "--no-render")
        self.assertEqual(code, 0)
        self.assertIn("model: up to date", err)

    def test_import_round_trip(self):
        """Import the build's own LOD0 GLB: the centreline comes back within
        centimetres and the rebuilt surface matches the mesh."""
        import numpy as np
        from tgen import geom, model as tm
        out_dir = os.path.join(self.dir, "reimport")
        code, out, err = run("import", self.p("visual", "valle_verde_lod0.glb"), "--out", out_dir, "--quality", "draft",
                             "--license", "original", "--no-render")
        self.assertEqual(code, 0, out.get("validation") or err[-1500:])
        a = tm.TrackModel.load(self.p("track.json"))
        b = tm.TrackModel.load(os.path.join(out_dir, "track.json"))
        pb = b.xyz() + np.array(b.info["import_offset_m"])
        d, _, _ = geom.point_segment_distance(pb[:, :2], a.xyz()[:, :2], np.roll(a.xyz(), -1, axis=0)[:, :2])
        self.assertLess(float(d.mean()), 0.05)
        self.assertLess(abs(a.length - b.length) / a.length, 0.002)
        self.assertLess(out["import"]["surface_fidelity"]["rms_m"], 0.02)
        self.assertIsNotNone(b.elements["pit_lane"])

    def test_obj_import_with_mapping(self):
        from tgen import model as tm, obj, pipeline, visual
        w = pipeline.Work(self.work)
        m, hf = w.load()
        road = visual.road_meshes(m, hf, 1)
        path = os.path.join(self.dir, "road.obj")
        obj.write(path, road)
        mapping = os.path.join(self.dir, "roles.json")
        with open(mapping, "w") as f:
            json.dump({"asphalt|line_paint": "road", "kerb": "kerb", "grass": "grass", "gravel": "gravel", "runoff": "runoff"}, f)
        code, out, err = run("import", path, "--up", "z", "--start", "0,0", "--mapping", mapping, "--out", os.path.join(self.dir, "objimp"),
                             "--quality", "draft", "--no-render")
        self.assertIn(code, (0, 1), err[-1500:])
        self.assertAlmostEqual(out["length_m"], m.length, delta=m.length * 0.005)
        self.assertEqual(out["import"]["start"], "--start")

    def test_refine_converges_on_a_moved_reference(self):
        import numpy as np
        from tgen import model as tm
        work = os.path.join(self.dir, "refine")
        shutil.copytree(self.work, work)
        m = tm.TrackModel.load(os.path.join(work, "track.json"))
        d = np.abs(((m.s - 1500 + m.length / 2) % m.length) - m.length / 2)
        bump = 4.0 * np.exp(-0.5 * (d / 60) ** 2)
        pts = np.column_stack([m.x + m.left[:, 0] * bump, m.y + m.left[:, 1] * bump])
        ref = os.path.join(self.dir, "ref.json")
        with open(ref, "w") as f:
            json.dump({"frame": "track", "points": pts.tolist()}, f)
        code, out, _ = run("compare", work, "--reference", ref, "--tolerance", "0.3")
        self.assertEqual(code, 1, "a 4 m bump fails the comparison")
        code, out, _ = run("refine", work, "--reference", ref, "--tolerance", "0.3", "--max-iter", "6")
        self.assertEqual(code, 0, out)
        self.assertLess(out["final"]["max_m"], 0.9)
        self.assertTrue(out["validation"]["ok"])
        self.assertTrue(os.path.isfile(os.path.join(work, "refine", "iter_01.png")))

    def test_compare_with_a_plan_image(self):
        """A drawn map (rotated, at an unknown scale) aligns to the layout."""
        import numpy as np
        from tgen import model as tm, png
        m = tm.TrackModel.load(self.p("track.json"))
        a = np.radians(25)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        xy = (m.xyz()[:, :2] @ R.T) / 3.0  # 3 m per pixel
        xy -= xy.min(axis=0) - 20
        H, W = int(xy[:, 1].max()) + 20, int(xy[:, 0].max()) + 20
        img = np.ones((H, W, 3))
        for x, y in xy:
            img[H - int(y) - 3:H - int(y) + 2, int(x) - 2:int(x) + 3] = 0.1
        path = os.path.join(self.dir, "map.png")
        png.write(path, img)
        code, out, _ = run("compare", self.work, "--reference", path, "--tolerance", "6")
        self.assertEqual(code, 0, out)
        self.assertAlmostEqual(out["metres_per_pixel"], 3.0, delta=0.3)
        self.assertGreater(out["iou_dilated"], 0.3)

    @unittest.skipUnless(have_cargo(), "needs cargo and the apex-sim repository")
    def test_apex_sim_drives_it(self):
        code, out, err = run("sim-check", self.work, "--laps", "1", timeout=3600)
        self.assertEqual(code, 0, out)
        self.assertEqual(out["track_info"]["exit"], 0)
        laps = out["robot_laps"]["summary_json"]
        self.assertIn("valid", json.dumps(laps))


class CliErrors(unittest.TestCase):
    def test_bad_spec_is_exit_2(self):
        d = tmpdir("tg_bad_")
        try:
            p = os.path.join(d, "bad.json")
            with open(p, "w") as f:
                json.dump({"spec_version": "1.0", "track": {"name": "x"}, "layout": {"target_length_m": 3000, "corner_count": 9, "bogus": 1}}, f)
            code, out, _ = run("check", p)
            self.assertEqual(code, 2)
            self.assertEqual(out["error"], "invalid spec")
        finally:
            cleanup(d)

    def test_missing_package_is_exit_5(self):
        d = tmpdir("tg_empty_")
        try:
            code, out, _ = run("validate", d)
            self.assertEqual(code, 5)
        finally:
            cleanup(d)

    def test_doctor(self):
        code, out, _ = run("doctor")
        self.assertEqual(code, 0)
        self.assertTrue(out["numpy"])


@needs_numpy
@unittest.skipUnless(have_cargo() and spa_raw(), "needs cargo and data/raw/spa")
class RealCircuit(unittest.TestCase):
    """Spa-Francorchamps from the raw data already on disk (no download)."""

    @classmethod
    def setUpClass(cls):
        from tgen import runtime
        cls.dir = tmpdir("tg_spa_")
        recipe = os.path.join(runtime.repo_root(), "data", "tracks", "import", "spa.toml")
        cls.code, cls.out, cls.err = run("reconstruct", recipe, "--quality", "draft", "--out", os.path.join(cls.dir, "spa"), "--no-render")

    @classmethod
    def tearDownClass(cls):
        cleanup(cls.dir)

    def test_builds_and_validates(self):
        self.assertEqual(self.code, 0, self.out.get("validation") or self.err[-2000:])

    def test_measured_against_its_sources(self):
        acc = self.out["layout_accuracy"]
        self.assertLess(acc["vs_osm"]["mean_m"], 1.5)
        self.assertLess(acc["vs_dtm"]["rms_m"], 0.1)
        self.assertAlmostEqual(self.out["length_m"], 7004, delta=50)

    def test_provenance_classes(self):
        with open(os.path.join(self.dir, "spa", "report", "quality.json")) as f:
            q = json.load(f)
        self.assertIn("elevation", q["by_class"]["survey"])
        self.assertIn("layout", q["by_class"]["gis"])
        self.assertIn("kerbs", q["by_class"]["procedural"])
        self.assertFalse(q["laser_scanned_surface"])
        self.assertTrue(any("CC BY" in (s.get("license") or "") for s in q["sources"]))

    def test_nothing_in_data_tracks_changed(self):
        from tgen import runtime
        with open(os.path.join(runtime.repo_root(), "data", "tracks", "library.toml"), encoding="utf-8") as f:
            self.assertNotIn("track-gen", f.read())


@unittest.skipUnless(have_cargo(), "needs cargo and the apex-sim repository")
class Consent(unittest.TestCase):
    def test_missing_raw_data_needs_consent(self):
        """A recipe whose data is not on disk stops with exit 7 and the list."""
        from tgen import runtime
        d = tmpdir("tg_consent_")
        try:
            src = os.path.join(runtime.repo_root(), "data", "tracks", "import", "spa.toml")
            with open(src, encoding="utf-8") as f:
                text = f.read().replace('raw = "raw/spa"', 'raw = "raw/track_gen_test_nothing_here"')
            recipe = os.path.join(d, "spa_elsewhere.toml")
            with open(recipe, "w", encoding="utf-8") as f:
                f.write(text)
            code, out, _ = run("reconstruct", recipe, "--out", os.path.join(d, "w"), "--quality", "draft")
            self.assertEqual(code, 7, out)
            self.assertTrue(out["consent_needed"])
            self.assertGreaterEqual(len(out["would_download"]), 3)
        finally:
            cleanup(d)


if __name__ == "__main__":
    unittest.main()
