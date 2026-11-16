"""Spec, schema, CLI argument handling and the GLB reader. No Blender."""

import copy
import json
import os
import struct
import unittest

import helpers
from helpers import run, spec, write_spec

from vgen import glb, refine


class SpecValidation(unittest.TestCase):
    def test_templates_and_example_validate(self):
        for name in spec.list_templates():
            with self.subTest(template=name):
                r = spec.resolve(spec.load_template(name))
                self.assertEqual(r["vehicle"]["class"], name)
        r = spec.resolve(spec.load_file(helpers.EXAMPLE))
        self.assertEqual(r["vehicle"]["id"], "apex_gt3_prototype")

    def test_provenance_kept_apart(self):
        r = spec.resolve(spec.load_file(helpers.EXAMPLE))
        by_path = {p["path"]: p for p in r["provenance"]}
        self.assertEqual(by_path["/dimensions/length"]["source"], "design")       # example overrides
        self.assertEqual(by_path["/dimensions/wheelbase"]["source"], "inferred")  # class template
        self.assertEqual(by_path["/physics/mass_kg"]["source"], "design")
        self.assertNotIn("measured", {p["source"] for p in r["provenance"]}, "a fictional car has no measured values")

    def test_measured_value_and_tolerance(self):
        s = spec.load_file(helpers.EXAMPLE)
        s["dimensions"]["wheelbase"] = {"value": 2.70, "source": "measured", "tolerance": 0.002, "reference": "drawing A-1"}
        r = spec.resolve(s)
        p = next(p for p in r["provenance"] if p["path"] == "/dimensions/wheelbase")
        self.assertEqual((p["source"], p["tolerance"], p["reference"]), ("measured", 0.002, "drawing A-1"))
        self.assertAlmostEqual(r["derived"]["x_front_axle"] - r["derived"]["x_rear_axle"], 2.70)

    def test_schema_errors_have_paths(self):
        s = spec.load_file(helpers.EXAMPLE)
        s["dimensions"]["length"] = "long"
        s["bogus"] = 1
        with self.assertRaises(spec.SpecError) as cm:
            spec.resolve(s)
        paths = {p for p, _ in cm.exception.issues}
        self.assertIn("/bogus", paths)
        self.assertTrue(any(p.startswith("/dimensions/length") for p in paths))

    def test_semantic_errors(self):
        base = spec.load_file(helpers.EXAMPLE)
        cases = {
            "tire outside body": ({"dimensions": {"track_front": 2.0}}, "/wheels/front"),
            "overhangs exceed length": ({"dimensions": {"front_overhang": 3.0}}, "/dimensions"),
            "panel line order": ({"body": {"panel_lines": {"u_cowl": 1.9}}}, "/body/panel_lines"),
            "lod ratios": ({"lods": [{"level": 0, "ratio": 1.0}, {"level": 1, "ratio": 1.0}]}, "/lods"),
        }
        for name, (over, path) in cases.items():
            with self.subTest(name):
                with self.assertRaises(spec.SpecError) as cm:
                    spec.resolve(spec.deep_merge(base, over))
                self.assertIn(path, {p for p, _ in cm.exception.issues})

    def test_station_rows_checked(self):
        full = helpers.example_full()
        rows = full["body"]["stations"]["rows"]
        rows[3], rows[4] = rows[4], rows[3]
        with self.assertRaises(spec.SpecError) as cm:
            spec.resolve(full)
        self.assertIn("/body/stations/rows", {p for p, _ in cm.exception.issues})

    def test_hash_stable_and_sensitive(self):
        a = spec.resolve(spec.load_file(helpers.EXAMPLE))["spec_hash"]
        b = spec.resolve(spec.load_file(helpers.EXAMPLE))["spec_hash"]
        self.assertEqual(a, b)
        s = spec.load_file(helpers.EXAMPLE)
        s["dimensions"]["wheelbase"] = 2.70
        self.assertNotEqual(a, spec.resolve(s)["spec_hash"])

    def test_u_to_x_roundtrip(self):
        d = spec.resolve(spec.load_file(helpers.EXAMPLE))["derived"]
        for u in (-1.0, -0.4, 0.0, 0.5, 1.0, 1.7, 2.0):
            self.assertAlmostEqual(spec.x_to_u(spec.u_to_x(u, d), d), u)
        self.assertAlmostEqual(spec.u_to_x(2.0, d), d["x_nose"])
        self.assertAlmostEqual(spec.u_to_x(-1.0, d), d["x_tail"])


class RefineMath(unittest.TestCase):
    def test_edits_are_damped_clamped_and_consistent(self):
        full = helpers.example_full()
        cols = full["body"]["stations"]["columns"]
        edits = {(5, "top"): 0.5, (5, "hw"): -0.5, (2, "floor_rise"): 1.0}
        out, applied = refine.apply_edits(full, edits)
        row, old = out["body"]["stations"]["rows"][5], full["body"]["stations"]["rows"][5]
        self.assertAlmostEqual(row[cols.index("top")] - old[cols.index("top")], refine.MAX_STEP, places=5)
        self.assertLessEqual(row[cols.index("c5y")], row[cols.index("hw")] - row[cols.index("sh_in")])
        self.assertLess(row[cols.index("top_hw")], row[cols.index("c5y")])
        self.assertEqual(len(applied), 3)
        self.assertEqual(full["body"]["stations"]["rows"][5], old, "input spec must not be modified")

    def test_side_view_edges_map_to_stations(self):
        r = spec.resolve(helpers.example_full())
        x = refine.station_x(r, 0.28)  # a roof station
        prof = [{"x": x + dx, "d_top": -0.02, "d_bottom": 0.0} for dx in (-0.02, 0.0, 0.02)]
        edits, conflicts, _ = refine.station_edits(r, [{"view": "left", "profiles": prof}])
        i = [row[0] for row in r["body"]["stations"]["rows"]].index(0.28)
        self.assertAlmostEqual(edits[(i, "top")], -0.02 / r["dimensions"]["height"])
        self.assertEqual(conflicts, [])


def tiny_glb(path, corrupt=False):
    """One triangle, written by hand."""
    pos = struct.pack("<9f", 0, 0, 0, 1, 0, 0, 0, 1, 0)
    idx = struct.pack("<3H", 0, 1, 2) + b"\x00\x00"
    binc = pos + idx
    g = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
         "nodes": [{"name": "tri", "mesh": 0, "translation": [0, 0, 5]}],
         "meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 1}]}],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3", "min": [0, 0, 0], "max": [1, 1, 0]},
                       {"bufferView": 1, "componentType": 5123, "count": 3 if not corrupt else 30, "type": "SCALAR"}],
         "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 36}, {"buffer": 0, "byteOffset": 36, "byteLength": 6}],
         "buffers": [{"byteLength": len(binc)}]}
    js = json.dumps(g).encode()
    js += b" " * (-len(js) % 4)
    total = 12 + 8 + len(js) + 8 + len(binc)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, total))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(binc), 0x004E4942) + binc)
    return path


class GlbReader(unittest.TestCase):
    def test_valid_file(self):
        p = tiny_glb(os.path.join(helpers.tmpdir("vg_glb_"), "t.glb"))
        info = glb.inspect(p)
        self.assertTrue(info["valid"], info["problems"])
        self.assertEqual(info["triangles"], 1)
        self.assertEqual(info["bbox"], [[0, 0, 5], [1, 1, 5]])

    def test_corrupt_files(self):
        d = helpers.tmpdir("vg_glb_")
        info = glb.inspect(tiny_glb(os.path.join(d, "bad.glb"), corrupt=True))
        self.assertFalse(info["valid"])
        self.assertTrue(any("overruns" in p for p in info["problems"]))
        p = os.path.join(d, "trunc.glb")
        with open(tiny_glb(os.path.join(d, "ok.glb")), "rb") as f:
            data = f.read()
        with open(p, "wb") as f:
            f.write(data[:-5])
        self.assertFalse(glb.inspect(p)["valid"])


class CliErrors(unittest.TestCase):
    def test_bad_spec_exit_2(self):
        d = helpers.tmpdir("vg_cli_")
        s = spec.load_file(helpers.EXAMPLE)
        s["dimensions"]["track_front"] = 2.5
        code, out, _ = run("check", write_spec(os.path.join(d, "bad.json"), s))
        self.assertEqual(code, 2)
        self.assertFalse(out["ok"])
        self.assertTrue(any(i["path"] == "/wheels/front" for i in out["issues"]))

    def test_not_json_exit_2(self):
        d = helpers.tmpdir("vg_cli_")
        p = os.path.join(d, "x.json")
        with open(p, "w") as f:
            f.write("{nope")
        self.assertEqual(run("check", p)[0], 2)

    def test_unsupported_topology_exit_2(self):
        d = helpers.tmpdir("vg_cli_")
        code, out, _ = run("init", "--class", "formula", "--name", "Open wheeler", "--out", os.path.join(d, "f.json"))
        self.assertEqual(code, 0)
        self.assertFalse(out["supported"])
        code, out, _ = run("generate", os.path.join(d, "f.json"), "--out", os.path.join(d, "w"))
        self.assertEqual(code, 2)
        self.assertIn("/body/topology", [i["path"] for i in out["issues"]])

    def test_missing_workdir_exit_5(self):
        code, out, _ = run("validate", os.path.join(helpers.tmpdir("vg_cli_"), "nothing"))
        self.assertEqual(code, 5)

    def test_init_writes_valid_partial_and_full_specs(self):
        d = helpers.tmpdir("vg_cli_")
        for flag in ([], ["--full"]):
            p = os.path.join(d, f"s{len(flag)}.json")
            code, out, _ = run("init", "--class", "gt3", "--name", "My Prototype", "--out", p, *flag)
            self.assertEqual(code, 0, out)
            self.assertEqual(out["id"], "my_prototype")
            self.assertEqual(run("check", p)[0], 0)
        self.assertEqual(run("init", "--class", "gt3", "--name", "My Prototype", "--out", p)[0], 2, "refuses to overwrite")


class Install(unittest.TestCase):
    def test_install_copy_is_self_contained(self):
        import subprocess
        import sys
        dest = helpers.tmpdir("vg_inst_")
        inst = os.path.join(helpers.SCRIPTS, "install.py")
        for target in ("codex-project", "claude-project"):
            p = subprocess.run([sys.executable, inst, "--target", target, "--dest", dest], capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            out = json.loads(p.stdout)
            self.assertTrue(os.path.exists(os.path.join(out["installed"], "SKILL.md")))
            cli = os.path.join(out["installed"], "scripts", "vehicle_gen.py")
            ex = os.path.join(out["installed"], "assets", "examples", "gt3_fictional", "vehicle.json")
            c = subprocess.run([sys.executable, cli, "check", ex], capture_output=True, text=True)
            self.assertEqual(c.returncode, 0, c.stdout + c.stderr)
            again = subprocess.run([sys.executable, inst, "--target", target, "--dest", dest], capture_output=True, text=True)
            self.assertEqual(again.returncode, 2, "refuses to overwrite without --force")


if __name__ == "__main__":
    unittest.main()
