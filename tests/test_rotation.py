"""軸平行な直線まわりの任意角の回転 (IR v16) のIR往復、変換との合成、B-Rep変換、検査の検証。"""

from dataclasses import replace
import json
import math
import random
import unittest

from typedsolid import (
    Assembly, Box, Cylinder, Feature, Model, Move, Part, Placement, Policy, Rotation, Step, _native,
    mirror_feature, rotate_feature, tilt_feature, tilt_features, translate_feature,
)
from typedsolid.cadquery import build
from typedsolid.lint import lint_model

POLICY = Policy(min_feature_mm=1.0)


def turned(rotation: Rotation, point):
    """回転の基準式。Rust coreの`Rotation::matrix`と独立に書く。"""
    a = math.radians(rotation.angle_deg)
    c, s = math.cos(a), math.sin(a)
    p = [point[i] - rotation.pivot[i] for i in range(3)]
    if rotation.axis == "x":
        q = (p[0], c * p[1] - s * p[2], s * p[1] + c * p[2])
    elif rotation.axis == "y":
        q = (c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2])
    else:
        q = (c * p[0] - s * p[1], s * p[0] + c * p[1], p[2])
    return tuple(q[i] + rotation.pivot[i] for i in range(3))


def inside(feature: Feature, point) -> bool:
    """箱featureの点包含。回転は逆回転で形状の座標へ戻して判定する。"""
    if feature.rotation is not None:
        point = turned(replace(feature.rotation, angle_deg=-feature.rotation.angle_deg), point)
    box = feature.shape
    return all(box.min[i] < point[i] < box.max[i] for i in range(3))


def volume(shape) -> float:
    return sum(abs(solid.Volume()) for solid in shape.Solids())


def plate() -> Feature:
    return Feature("plate", Box((0.0, 0.0, 0.0), (20.0, 10.0, 2.0)))


class RotationTests(unittest.TestCase):
    def test_tilted_feature_round_trips_through_ir_v16(self):
        tilted = tilt_feature(plate(), "x", 35.0, pivot=(0.0, 0.0, 1.0))
        model = Model((Part("p", (tilted,)),), policy=POLICY)
        data = json.loads(model.to_json())
        self.assertEqual(data["schema_version"], 16)
        self.assertEqual(data["parts"][0]["features"][0]["rotation"], {"axis": "x", "angle_deg": 35.0, "pivot": [0.0, 0.0, 1.0]})
        self.assertEqual(Model.from_json(model.to_json()).parts[0].features, (tilted,))
        # 回転を持たないfeatureのJSONには rotation が現れない。
        plain = json.loads(Model((Part("p", (plate(),)),), policy=POLICY).to_json())
        self.assertNotIn("rotation", plain["parts"][0]["features"][0])

    def test_schema_15_input_without_rotation_is_upgraded_and_with_rotation_rejected(self):
        data = json.loads(Model((Part("p", (plate(),)),), policy=POLICY).to_json())
        data["schema_version"] = 15
        upgraded = json.loads(_native.normalize_model(json.dumps(data)))
        self.assertEqual(upgraded["schema_version"], 16)
        data["parts"][0]["features"][0]["rotation"] = {"axis": "z", "angle_deg": 10.0, "pivot": [0.0, 0.0, 0.0]}
        with self.assertRaisesRegex(ValueError, "rotation"):
            _native.normalize_model(json.dumps(data))

    def test_invalid_rotation_is_rejected(self):
        for rotation in (Rotation("x", math.nan), Rotation("x", 400.0), Rotation("x", 10.0, (math.inf, 0.0, 0.0))):
            with self.subTest(rotation=rotation):
                model = Model((Part("p", (replace(plate(), rotation=rotation),)),), policy=POLICY)
                with self.assertRaises(ValueError):
                    model.to_json()
        with self.assertRaises(ValueError):
            tilt_feature(tilt_feature(plate(), "x", 10.0), "y", 10.0)

    def test_same_axis_tilts_compose_into_one_rotation(self):
        rng = random.Random(7)
        once = tilt_feature(plate(), "z", 30.0, pivot=(3.0, 4.0, 0.0))
        twice = tilt_feature(once, "z", 50.0, pivot=(-2.0, 1.0, 0.0))
        self.assertAlmostEqual(twice.rotation.angle_deg, 80.0)
        for _ in range(200):
            p = (rng.uniform(-10, 30), rng.uniform(-10, 30), rng.uniform(-1, 3))
            stepwise = turned(Rotation("z", 50.0, (-2.0, 1.0, 0.0)), turned(Rotation("z", 30.0, (3.0, 4.0, 0.0)), p))
            composed = turned(twice.rotation, p)
            for i in range(3):
                self.assertAlmostEqual(stepwise[i], composed[i], places=9)
        # 打ち消し合う回転は平行移動になり、回転を持たない形状に戻る。
        back = tilt_feature(once, "z", -30.0, pivot=(0.0, 0.0, 0.0))
        self.assertIsNone(back.rotation)
        for _ in range(200):
            p = (rng.uniform(-10, 30), rng.uniform(-10, 30), rng.uniform(-1, 3))
            moved = turned(Rotation("z", -30.0), turned(Rotation("z", 30.0, (3.0, 4.0, 0.0)), p))
            self.assertEqual(inside(back, moved), inside(plate(), p))
        # 角度は (-180, 180] に正規化する。
        self.assertAlmostEqual(tilt_feature(once, "z", 200.0).rotation.angle_deg, -130.0)
        self.assertEqual([f.id for f in tilt_features((plate(), plate()), "y", 5.0, prefix="t_")], ["t_plate", "t_plate"])

    def test_axis_parallel_transforms_carry_the_rotation(self):
        """移動・直角回転・鏡映・Placementを回したfeatureへ掛けた結果が、点の写像と一致することを確かめる。"""
        rng = random.Random(11)
        tilted = tilt_feature(plate(), "x", 35.0, pivot=(5.0, 2.0, 1.0))
        points = [(rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(-30, 30)) for _ in range(3000)]
        cases = {
            "translate": (translate_feature(tilted, (4.0, -3.0, 7.0)), lambda p: (p[0] + 4.0, p[1] - 3.0, p[2] + 7.0)),
            "rotate_z_90": (
                rotate_feature(tilted, "z", 90, center=(1.0, 2.0, 0.0)),
                lambda p: (1.0 - (p[1] - 2.0), 2.0 + (p[0] - 1.0), p[2]),
            ),
            "rotate_y_270": (
                rotate_feature(tilted, "y", 270),
                lambda p: turned(Rotation("y", 270.0), p),
            ),
            "mirror_y": (mirror_feature(tilted, "y", 1.5), lambda p: (p[0], 3.0 - p[1], p[2])),
            "mirror_x": (mirror_feature(tilted, "x", 0.0), lambda p: (-p[0], p[1], p[2])),
        }
        placement = Placement(origin=(2.0, -1.0, 3.0), z_dir="minus_x", turn_deg=90)
        m = placement.matrix()
        cases["placement"] = (
            placement.feature(tilted),
            lambda p: tuple(sum(m[r][c] * p[c] for c in range(3)) + placement.origin[r] for r in range(3)),
        )
        for name, (moved, mapping) in cases.items():
            with self.subTest(name=name):
                hits = 0
                for p in points:
                    expected = inside(tilted, p)
                    hits += expected
                    self.assertEqual(inside(moved, mapping(p)), expected, p)
                self.assertGreater(hits, 0)

    def test_cadquery_solid_keeps_volume_and_turns_its_bounds(self):
        tilted = tilt_feature(plate(), "x", 30.0, pivot=(0.0, 0.0, 0.0))
        result = build(Model((Part("p", (tilted,)),), policy=POLICY))
        shape = result.shapes["p"]
        self.assertAlmostEqual(volume(shape), 20.0 * 10.0 * 2.0, places=6)
        bb = shape.BoundingBox()
        c, s = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
        ys = [c * y - s * z for y in (0.0, 10.0) for z in (0.0, 2.0)]
        zs = [s * y + c * z for y in (0.0, 10.0) for z in (0.0, 2.0)]
        self.assertAlmostEqual(bb.xmin, 0.0, places=5)
        self.assertAlmostEqual(bb.xmax, 20.0, places=5)
        self.assertAlmostEqual(bb.ymin, min(ys), places=5)
        self.assertAlmostEqual(bb.ymax, max(ys), places=5)
        self.assertAlmostEqual(bb.zmin, min(zs), places=5)
        self.assertAlmostEqual(bb.zmax, max(zs), places=5)

    def test_tilted_cut_removes_only_its_turned_volume(self):
        """板を斜めの円柱で貫いた穴の体積を、B-Repとvoxelの両方で確かめる。"""
        block = Feature("block", Box((-10.0, -10.0, 0.0), (10.0, 10.0, 6.0)))
        hole = tilt_feature(
            Feature("hole", Cylinder("z", (0.0, 0.0), 2.0, (-20.0, 26.0)), operation="cut"), "x", 20.0, pivot=(0.0, 0.0, 3.0),
        )
        result = build(Model((Part("p", (block, hole)),), policy=POLICY))
        # 厚さ6 mmの板を軸と20°をなす円柱が貫く穴の体積は π r² · 6 / cos 20°。
        expected = 20.0 * 20.0 * 6.0 - math.pi * 4.0 * 6.0 / math.cos(math.radians(20.0))
        self.assertAlmostEqual(volume(result.shapes["p"]), expected, places=4)
        self.assertEqual(len(result.shapes["p"].Solids()), 1)

    def test_tilted_pin_blocks_a_straight_lift_and_a_resting_plate_does_not(self):
        policy = Policy(
            voxel_mm=0.5,
            required=("valid_solid", "single_solid", "part_interference", "disassembly_path", "disassembly_separation"),
        )
        hole = tilt_feature(
            Feature("hole", Cylinder("z", (0.0, 0.0), 2.4, (-10.0, 16.0)), operation="cut"), "x", 30.0, pivot=(0.0, 0.0, 3.0),
        )
        base = Part("base", (Feature("block", Box((-10.0, -10.0, 0.0), (10.0, 10.0, 6.0))), hole))
        pin = Part("pin", (
            tilt_feature(Feature("shaft", Cylinder("z", (0.0, 0.0), 2.0, (-1.0, 12.0))), "x", 30.0, pivot=(0.0, 0.0, 3.0)),
        ))
        lift = Step("lift", ("pin",), (Move("plus_z"),))
        blocked = build(Model((base, pin), assembly=Assembly((lift,), 0.0), policy=policy))
        path = {c["status"] for c in blocked.report["checks"] if c["rule"] == "disassembly_path"}
        self.assertEqual(path, {"fail"})
        interference = {c["status"] for c in blocked.report["checks"] if c["rule"] == "part_interference"}
        self.assertEqual(interference, {"pass"})

        lid = Part("lid", (tilt_feature(Feature("panel", Box((-8.0, -8.0, 6.0), (8.0, 8.0, 8.0))), "z", 25.0),))
        free = build(Model((base, lid), assembly=Assembly((Step("lift", ("lid",), (Move("plus_z"),)),), 0.0), policy=policy))
        path = {c["status"] for c in free.report["checks"] if c["rule"] == "disassembly_path"}
        self.assertEqual(path, {"pass"})

    def test_linter_uses_the_turned_bounds(self):
        """斜めに置いたaddが他のfeatureに届く場合は孤立 (TS005) とせず、回した外接boxから外れたcutは空振り (TS004) とする。"""
        base = Feature("base", Box((0.0, 0.0, 0.0), (10.0, 10.0, 2.0)))
        arm = tilt_feature(Feature("arm", Box((10.0, 0.0, 0.0), (30.0, 10.0, 2.0))), "y", 30.0, pivot=(10.0, 0.0, 0.0))
        miss = tilt_feature(
            Feature("miss", Box((40.0, 0.0, 0.0), (44.0, 4.0, 2.0)), operation="cut"), "z", 10.0, pivot=(42.0, 2.0, 0.0),
        )
        codes = {i.code for i in lint_model(Model((Part("p", (base, arm, miss)),), policy=POLICY))}
        self.assertNotIn("TS005", codes)
        self.assertIn("TS004", codes)


if __name__ == "__main__":
    unittest.main()
