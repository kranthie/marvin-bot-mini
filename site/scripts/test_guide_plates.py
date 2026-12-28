"""Check the downloads with `python site/scripts/test_guide_plates.py` after guide_plates.py."""

import io
import json
import unittest
import xml.etree.ElementTree as ET
from itertools import combinations
from zipfile import ZipFile

import numpy as np
import trimesh
from guide_plates import OUT, _check_placement

from cad import fit_kit
from cad.build import DENSITY, PRINT_MM, all_parts


class GuidePlateTests(unittest.TestCase):
    def test_plates_match_the_checked_fit_kit(self):
        manifest = json.loads((OUT / "manifest.json").read_text())
        report = json.loads((OUT / "fit_only.json").read_text())
        expected = ["left_thigh", "left_shin", "torso"]
        self.assertEqual([p["id"] for p in manifest], [1, 2, 3])
        self.assertEqual([len(p["parts"]) for p in manifest], [3, 2, 11])
        self.assertEqual(len({p["file"] for p in manifest}), 3)
        self.assertEqual(set(report), set(expected))
        self.assertIn("knee_assembly", report["left_shin"])
        self.assertIn("torso_assembly", report["torso"])
        trials = {
            host.name: fit_kit.build_host(host, mounts, followers)[0]
            for host, mounts, followers in fit_kit.variants(all_parts())
            if host.name in expected
        }
        for plate, host in zip(manifest, expected, strict=True):
            with self.subTest(host=host):
                self.assertCountEqual(plate["parts"], report[host]["parts"])
                self.assertCountEqual(plate["parts"], trials[host].keys())
                self.assertCountEqual(plate["labels"].keys(), plate["parts"])
                self.check_archive(plate, trials[host])

    def check_archive(self, plate, solids):
        with ZipFile(OUT / plate["file"]) as archive:
            self.assertIsNone(archive.testzip())
            self.assertCountEqual(
                archive.namelist(),
                [
                    "[Content_Types].xml",
                    "_rels/.rels",
                    "3D/3dmodel.model",
                ],
            )
            types = ET.fromstring(archive.read("[Content_Types].xml"))
            self.assertEqual({e.get("Extension") for e in types}, {"rels", "model"})
            rels = ET.fromstring(archive.read("_rels/.rels"))
            self.assertEqual(rels[0].get("Target"), "/3D/3dmodel.model")
            model = ET.fromstring(archive.read("3D/3dmodel.model"))
        self.assertEqual(
            model.tag, "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}model"
        )
        self.assertEqual(model.get("unit"), "millimeter")
        objects = model.findall("{*}resources/{*}object")
        items = model.findall("{*}build/{*}item")
        self.assertEqual(len(objects), len(solids))
        self.assertEqual(len({o.get("id") for o in objects}), len(objects))

        placed = []
        volume = 0
        for name, obj, item in zip(plate["parts"], objects, items, strict=True):
            self.assertEqual(obj.get("partnumber"), "fit_only_" + name)
            self.assertEqual(obj.get("name"), "Fit only - " + plate["labels"][name])
            self.assertEqual(item.get("objectid"), obj.get("id"))
            transform = np.fromstring(item.get("transform"), sep=" ").reshape(4, 3)
            np.testing.assert_array_equal(transform[:3], np.eye(3))
            # Compare the actual XML mesh with the normal STL path, including
            # its original orientation and sub-micron vertex corrections.
            raw = fit_kit.encode(name, solids[name])
            ref = trimesh.load_mesh(io.BytesIO(raw), file_type="stl")
            vertices = [[float(v.get(k)) for k in "xyz"] for v in obj.findall(".//{*}vertex")]
            faces = [
                [int(t.get(k)) for k in ("v1", "v2", "v3")] for t in obj.findall(".//{*}triangle")
            ]
            np.testing.assert_array_equal(vertices, ref.vertices)
            np.testing.assert_array_equal(faces, ref.faces)
            mesh = trimesh.Trimesh(vertices, faces, process=False)
            self.assertTrue(mesh.is_volume and mesh.body_count == 1)
            volume += mesh.volume
            lo, hi = mesh.bounds + transform[3]
            self.assertAlmostEqual(lo[2], 0, places=5)
            self.assertLessEqual(hi[2], PRINT_MM[2])
            self.assertTrue(np.all(lo[:2] >= 8) and np.all(hi[:2] <= np.array(PRINT_MM[:2]) - 8))
            placed.append((lo[:2], hi[:2]))
        for (lo, hi), (start, end) in combinations(placed, 2):
            self.assertTrue(np.any(lo >= end + 8) or np.any(start >= hi + 8))
        self.assertEqual(plate["solid_g"], round(volume * DENSITY["pa_cf"] / 1e6, 1))

    def test_rejects_invalid_layouts(self):
        placed = {}
        box = np.array([[20, 20, 0], [50, 50, 10]])
        _check_placement("first", box, placed)
        for offset in [[35, 0, 0], [0, 0, 1], [0, -15, 0], [180, 0, 0]]:
            with self.assertRaises(ValueError):
                _check_placement("second", box + offset, placed)


if __name__ == "__main__":
    unittest.main()
