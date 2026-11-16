"""End-to-end tests: the real CLI driving real Blender, headless. No
mocks of the geometry. Skipped when Blender is not installed.

The example builds once (draft preset) and the tests read its outputs;
tests that change parameters build their own variants.
"""

import json
import math
import os
import shutil
import unittest

import helpers
from helpers import run, spec, write_spec

from vgen import glb

BLENDER = helpers.have_blender()


def load(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


@unittest.skipUnless(BLENDER, "Blender not installed")
class ExampleBuild(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = helpers.tmpdir("vg_e2e_")
        cls.work = os.path.join(cls.dir, "work")
        cls.code, cls.out, cls.err = run("build", helpers.EXAMPLE, "--out", cls.work, "--preset", "draft")
        if "workdir" not in cls.out:
            raise AssertionError(f"build failed: {cls.out} {cls.err[-2000:]}")
        cls.manifest = load(os.path.join(cls.work, "build", "manifest.json"))
        cls.report = load(os.path.join(cls.work, "validation", "report.json"))
        cls.resolved = load(os.path.join(cls.work, "spec.resolved.json"))
        cls.comps = {c["name"]: c for c in cls.manifest["components"]}

    def finding(self, id_, contains):
        return [f for f in self.report["findings"] if f["id"] == id_ and contains in f["message"]]

    def test_build_passes_quality_gate(self):
        self.assertEqual(self.code, 0, [f["message"] for f in self.out.get("errors", [])])
        self.assertTrue(self.report["passed"])
        self.assertEqual(self.report["counts"]["error"], 0)
        ran = {c["id"] for c in self.report["checks"]}
        for need in ("G001", "G002", "G003", "G004", "G005", "G006", "G008", "R001", "R002", "R003", "R004", "R005",
                     "P001", "P002", "P003", "P004", "P005", "E001", "E002", "E003"):
            self.assertIn(need, ran)
        self.assertTrue(os.path.exists(os.path.join(self.work, "validation", "report.md")))

    def test_required_components_and_hierarchy(self):
        for name in self.manifest["required_components"] + self.manifest["required_empties"]:
            self.assertIn(name, self.comps)
        c = self.comps
        self.assertEqual(c["tire_FL"]["parent"], "wheel_FL")
        self.assertEqual(c["rim_RR"]["parent"], "wheel_RR")
        self.assertEqual(c["wheel_FL"]["parent"], "corner_FL")
        self.assertEqual(c["caliper_FL"]["parent"], "corner_FL", "calipers steer but do not spin")
        self.assertEqual(c["corner_FL"]["parent"], "chassis")
        self.assertEqual(c["body_hood"]["parent"], "body")
        self.assertEqual(c["aero_wing_main"]["parent"], "aero")
        self.assertEqual(c["body"]["parent"], "apex_gt3_prototype")
        # Every LOD1 mesh is a renamed copy of a LOD0 component under the same parent.
        for name, rec in c.items():
            if name.endswith("__lod1"):
                base = c[rec["component"]]
                self.assertEqual(rec["parent"].replace("__lod1", ""), base["parent"])

    def test_names_materials_and_pivots(self):
        mats = set(self.resolved["materials"])
        for rec in self.manifest["components"]:
            if rec["type"] != "MESH" or rec.get("collision"):
                continue
            self.assertTrue(rec["materials"], rec["name"])
            self.assertTrue(set(rec["materials"]) <= mats, rec["name"])
        for k, w in self.resolved["derived"]["wheels"].items():
            for n in (f"wheel_{k}", f"tire_{k}"):
                self.assertLess(math.dist(self.comps[n]["pivot"], w["center"]), 1e-3, n)
        door = self.comps["body_door_L"]
        x_hinge = spec.u_to_x(self.resolved["body"]["panel_lines"]["u_door_front"], self._body_derived())
        self.assertAlmostEqual(door["pivot"][0], x_hinge, places=3)

    def _body_derived(self):
        d = dict(self.resolved["derived"])
        d["x_nose"] -= self.resolved["body"]["nose_cap_depth"]
        d["x_tail"] += self.resolved["body"]["tail_cap_depth"]
        return d

    def test_dimensions(self):
        dims = self.resolved["dimensions"]
        body = [c for c in self.manifest["components"] if c["type"] == "MESH" and c.get("level") == 0
                and c["name"].startswith(("body_", "glass_"))]
        lo = [min(c["bbox"][0][k] for c in body) for k in range(3)]
        hi = [max(c["bbox"][1][k] for c in body) for k in range(3)]
        self.assertAlmostEqual(hi[0] - lo[0], dims["length"], delta=0.01)
        self.assertAlmostEqual(hi[1] - lo[1], dims["width"], delta=0.01)
        self.assertAlmostEqual(hi[2], dims["height"], delta=0.01)
        w = self.comps
        self.assertAlmostEqual(w["wheel_FL"]["pivot"][0] - w["wheel_RL"]["pivot"][0], dims["wheelbase"], places=4)
        self.assertAlmostEqual(w["wheel_FL"]["pivot"][1] - w["wheel_FR"]["pivot"][1], dims["track_front"], places=4)
        for k in ("FL", "FR", "RL", "RR"):
            self.assertAlmostEqual(w[f"tire_{k}"]["bbox"][0][2], 0.0, delta=0.003)

    def test_mesh_integrity_findings(self):
        bad = [f for f in self.report["findings"] if f["id"] in ("G004", "G005", "G006") and f["severity"] == "error"]
        self.assertEqual(bad, [])

    def test_uvs(self):
        for rec in self.manifest["components"]:
            if rec["type"] == "MESH" and not rec.get("collision"):
                self.assertIn("UVMap", rec["uv_layers"], rec["name"])
        ov = self.finding("P001", "livery layout overlap")
        self.assertTrue(ov)
        self.assertLess(ov[0]["measured"], 0.02)
        self.assertTrue(os.path.exists(os.path.join(self.work, "export", "livery_template.png")))
        layout = load(os.path.join(self.work, "export", "livery_layout.json"))
        self.assertEqual(layout["layout"], "stable_v1")

    def test_lods(self):
        tris = self.manifest["triangles_per_level"]
        self.assertGreaterEqual(len(tris), 3)
        self.assertGreater(tris["0"], tris["1"])
        self.assertGreater(tris["1"], tris["2"])
        for lvl, views in self.report["lod_iou"].items():
            need = self.resolved["validation"]["lod_min_silhouette_iou"][int(lvl)]
            for v, iou in views.items():
                self.assertGreaterEqual(iou, need, f"LOD{lvl} {v}")

    def test_exports_valid_and_reopen(self):
        files = self.out["files"]
        vid = "apex_gt3_prototype"
        for name in (f"{vid}_lod0.glb", f"{vid}_lod1.glb", f"{vid}_lod2.glb", f"{vid}_collision.glb", f"{vid}.apex.glb"):
            self.assertIn(name, files)
            info = glb.inspect(files[name])
            self.assertTrue(info["valid"], info["problems"])
        lod0 = glb.inspect(files[f"{vid}_lod0.glb"])
        lod2 = glb.inspect(files[f"{vid}_lod2.glb"])
        self.assertLess(lod2["triangles"], lod0["triangles"])
        self.assertTrue(set(lod2["nodes"]) <= set(lod0["nodes"]), "LOD files share one hierarchy")
        # glTF axes: +Z forward is the longest extent, +Y up.
        (lo, hi) = lod0["bbox"]
        ext = [hi[k] - lo[k] for k in range(3)]
        self.assertEqual(ext.index(max(ext)), 2)
        self.assertAlmostEqual(lo[1], 0.0, delta=0.01)
        apex = glb.inspect(files[f"{vid}.apex.glb"])
        for part in ("body", "body_lod1", "body_lod2", "wheel_front", "wheel_rear", "steering_wheel", "mirror_left", "mirror_right", "eye"):
            self.assertIn(part, apex["nodes"])
        phys = load(os.path.join(self.work, "export", f"{vid}.physics.json"))
        self.assertEqual(phys["mass_kg"]["source"], "design")
        self.assertIn("not_derived_from_geometry", phys)
        self.assertGreater(phys["frontal_area_m2"]["value"], 1.5)
        errs = [f for f in self.report["findings"] if f["id"].startswith("E") and f["severity"] == "error"]
        self.assertEqual(errs, [])

    def test_renders(self):
        views = self.out["files"]  # noqa: F841 (build output has file list)
        rd = os.path.join(self.work, "renders")
        for v in ("left", "right", "front", "rear", "top", "three_quarter_front", "three_quarter_rear", "cockpit"):
            self.assertTrue(os.path.getsize(os.path.join(rd, f"{v}.png")) > 10000, v)
        self.assertTrue(os.path.exists(os.path.join(rd, "contact_sheet.png")))
        self.assertTrue(self.finding("R001", "silhouette IoU"))

    def test_incremental_rebuild_skips(self):
        code, out, _ = run("build", helpers.EXAMPLE, "--out", self.work, "--preset", "draft")
        self.assertEqual(code, 0)
        for st in ("generate", "lods", "render", "export"):
            self.assertTrue(out["stages"][st]["skipped"], st)

    def test_livery_swap_keeps_geometry(self):
        work = os.path.join(self.dir, "livery_copy")
        shutil.copytree(self.work, work)
        img = os.path.join(self.work, "export", "livery_template.png")
        code, out, _ = run("livery", work, "--image", img)
        self.assertEqual(code, 0, out)
        self.assertEqual(out["geometry_changed"], [])
        self.assertGreater(out["meshes_checked"], 100)
        code, out, _ = run("livery", work, "--primary", "0.1,0.6,0.2", "--number", "8")
        self.assertEqual(code, 0, out)


@unittest.skipUnless(BLENDER, "Blender not installed")
class Parameters(unittest.TestCase):
    """Changing the spec changes the geometry the expected way; the same
    spec gives the same geometry."""

    @classmethod
    def setUpClass(cls):
        cls.dir = helpers.tmpdir("vg_param_")

    def gen(self, name, data):
        p = write_spec(os.path.join(self.dir, f"{name}.json"), data)
        code, out, err = run("generate", p, "--out", os.path.join(self.dir, name), "--preset", "draft")
        self.assertEqual(code, 0, f"{out} {err[-1500:]}")
        return load(os.path.join(self.dir, name, "build", "manifest.json"))

    def test_determinism(self):
        s = spec.load_file(helpers.EXAMPLE)
        a = self.gen("det_a", s)
        b = self.gen("det_b", s)
        ha = {c["name"]: c.get("hash") for c in a["components"] if c["type"] == "MESH"}
        hb = {c["name"]: c.get("hash") for c in b["components"] if c["type"] == "MESH"}
        self.assertEqual(ha, hb)

    def test_wheelbase_and_wing(self):
        base = spec.load_file(helpers.EXAMPLE)
        s = spec.deep_merge(base, {"dimensions": {"wheelbase": {"value": 2.73, "source": "design"}, "front_overhang": {"value": 0.97, "source": "design"}},
                                   "aero": {"rear_wing": {"top_z": 1.30}}})
        m = {c["name"]: c for c in self.gen("wb", s)["components"]}
        self.assertAlmostEqual(m["wheel_FL"]["pivot"][0] - m["wheel_RL"]["pivot"][0], 2.73, places=4)
        self.assertAlmostEqual(m["aero_wing_main"]["bbox"][1][2], 1.30, delta=0.02)
        body = [c for c in m.values() if c["type"] == "MESH" and c["name"].startswith(("body_", "glass_"))]
        length = max(c["bbox"][1][0] for c in body) - min(c["bbox"][0][0] for c in body)
        self.assertAlmostEqual(length, 4.62, delta=0.01, msg="length is held while the wheelbase grows")

    def test_gt4_template_builds(self):
        m = self.gen("gt4", {"spec_version": "1.0", "template": "gt4", "vehicle": {"id": "gt4_test", "class": "gt4"}})
        names = {c["name"] for c in m["components"]}
        self.assertTrue(set(m["required_components"]) <= names, set(m["required_components"]) - names)
        self.assertNotIn("aero_dive_plane_L1", names, "the GT4 template disables dive planes")
        body = [c for c in m["components"] if c["type"] == "MESH" and c["name"].startswith(("body_", "glass_"))]
        width = max(c["bbox"][1][1] for c in body) - min(c["bbox"][0][1] for c in body)
        self.assertAlmostEqual(width, 1.96, delta=0.01)


@unittest.skipUnless(BLENDER, "Blender not installed")
class References(unittest.TestCase):
    """The reference loop on synthetic references: silhouettes of a
    perturbed car with known parameters."""

    def test_refine_recovers_perturbed_stations(self):
        d = helpers.tmpdir("vg_ref_")
        full = helpers.example_full()
        cols = full["body"]["stations"]["columns"]
        target = json.loads(json.dumps(full))
        target["vehicle"]["id"] = "target"
        for r in target["body"]["stations"]["rows"]:
            if 0.0 <= r[0] <= 0.5:
                r[cols.index("top")] -= 0.03
            if 0.3 <= r[0] <= 0.8:
                r[cols.index("hw")] -= 0.03
        tp = write_spec(os.path.join(d, "target.json"), target)
        self.assertEqual(run("generate", tp, "--out", os.path.join(d, "t"), "--preset", "draft")[0], 0)
        self.assertEqual(run("render", os.path.join(d, "t"), "--views", "left,top,front")[0], 0)
        code, out, _ = run("references-from", os.path.join(d, "t"), "--out", os.path.join(d, "refs"))
        self.assertEqual(code, 0)
        self.assertEqual(run("generate", helpers.EXAMPLE, "--out", os.path.join(d, "s"), "--preset", "draft")[0], 0)
        code, out, err = run("refine", os.path.join(d, "s"), "--references", os.path.join(d, "refs", "references.json"), "--iterations", "5")
        self.assertEqual(code, 0, f"{out} {err[-1500:]}")
        self.assertEqual(out["status"], "converged")
        first, best = out["iterations"][0], out["iterations"][out["best_iteration"]]
        self.assertGreater(best["score_iou"], first["score_iou"])
        self.assertLess(best["max_edge_error_m"], first["max_edge_error_m"])
        refined = load(out["best_spec"])
        start = full
        for col, rng in (("top", (0.0, 0.5)), ("hw", (0.3, 0.8))):
            j = cols.index(col)
            for rt, rr, rs in zip(target["body"]["stations"]["rows"], refined["body"]["stations"]["rows"], start["body"]["stations"]["rows"]):
                if rng[0] <= rt[0] <= rng[1]:
                    self.assertLess(abs(rr[j] - rt[j]), abs(rs[j] - rt[j]) * 0.35, f"{col} u={rt[0]}")
        hist = load(out["history"])
        self.assertTrue(all("changes" in it for it in hist["iterations"]))

    def test_refine_budget_stops(self):
        d = helpers.tmpdir("vg_ref_")
        refs = os.path.join(d, "refs")
        os.makedirs(refs)
        # A wildly different shape: a box silhouette the body can't match.
        self.assertEqual(run("generate", helpers.EXAMPLE, "--out", os.path.join(d, "s"), "--preset", "draft")[0], 0)
        self.assertEqual(run("render", os.path.join(d, "s"), "--views", "left")[0], 0)
        run("references-from", os.path.join(d, "s"), "--out", refs, "--views", "left")
        rj = load(os.path.join(refs, "references.json"))
        rj["images"][0]["frame"] = [f * 1.3 for f in rj["images"][0]["frame"]]  # wrong scale: unreachable
        write_spec(os.path.join(refs, "references.json"), rj)
        code, out, _ = run("refine", os.path.join(d, "s"), "--references", os.path.join(refs, "references.json"), "--iterations", "2")
        self.assertEqual(code, 1)
        self.assertNotEqual(out["status"], "converged")
        self.assertLessEqual(len(out["iterations"]), 2)

    def test_calibration_recovers_camera(self):
        import random
        from vgen import blender, cli
        d = helpers.tmpdir("vg_cal_")
        r = spec.resolve(spec.load_file(helpers.EXAMPLE))
        world = cli.builtin_landmarks(r)
        cam = {"location": [5.0, -4.5, 1.6], "look_at": [0.0, 0.0, 0.5], "lens_mm": 40}
        px = blender.run("project", {"camera": cam, "points": world, "size": [1920, 1080]}, d)["pixels"]
        rng = random.Random(3)
        noisy = {k: [u + rng.gauss(0, 0.5), v + rng.gauss(0, 0.5)] for k, (u, v) in px.items()}
        lm = write_spec(os.path.join(d, "lm.json"), {"size": [1920, 1080], "pixels": noisy})
        code, out, _ = run("calibrate", helpers.EXAMPLE, "--landmarks", lm, "--out", d)
        self.assertEqual(code, 0, out)
        self.assertLess(out["reprojection_rms_px"], 1.5)
        self.assertLess(math.dist(out["camera"]["location"], cam["location"]), 0.08)
        self.assertAlmostEqual(out["camera"]["lens_mm"], 40, delta=1.0)


if __name__ == "__main__":
    unittest.main()
