"""TypedSolid IR v17 の JSON Schema (Draft 2020-12) 生成。

エディタ補完、CIでの静的検証、およびcoding agentがIR JSONを生成・検証する際の機械可読な契約として使う。
Rust coreの `#[serde(deny_unknown_fields)]` と値域制約に合わせ、`additionalProperties: false` を設定する。
"""

from __future__ import annotations

__all__ = ["SCHEMA_VERSION_V17", "ir_json_schema"]

SCHEMA_VERSION_V17 = 17

_ID_PATTERN = r"^[a-z][a-z0-9_]{0,63}$"
_RULES = [
    "feature_thickness", "valid_solid", "single_solid", "keepout_clearance",
    "access_clearance", "part_interference", "mesh_manifold", "mesh_volume",
    "final_wall_thickness", "neck_section", "closed_cavity", "support_free",
    "disassembly_path", "disassembly_separation", "fastener_fit", "snap_fit",
    "fastener_release", "connector_fit", "resin_drain", "resin_suction",
    "milling_reach", "milling_corner", "mold_undercut", "mold_thick_wall",
    "mold_draft", "strength", "thermal", "modal", "stability",
    "print_feasibility", "mechanism_motion", "strap_strength", "dimensional_tolerance",
]


def _vec(length: int, *, min_val: float = -1e6, max_val: float = 1e6) -> dict:
    return {
        "type": "array",
        "items": {"type": "number", "minimum": min_val, "maximum": max_val},
        "minItems": length,
        "maxItems": length,
    }


def ir_json_schema() -> dict:
    """TypedSolid IR v17 の正規化済み JSON Schema (Draft 2020-12) を返す。"""
    return {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": "https://github.com/sabas0ba/typedsolid/schemas/ir-v17.schema.json",
        "title": "TypedSolid IR v17 Model",
        "description": "CADカーネル非依存の意味付きソリッドモデル中間表現 (単位: mm)。全Addの和から全Cutの和を差し引く。",
        "type": "object",
        "additionalProperties": False,
        "required": ["schema_version", "units", "parts", "keepouts", "policy"],
        "properties": {
            "schema_version": {
                "type": "integer",
                "minimum": 1,
                "maximum": SCHEMA_VERSION_V17,
                "default": SCHEMA_VERSION_V17,
                "description": "現行版は15。Rust coreは1〜14の旧版も読み込み時に15へ昇格する。",
            },
            "units": {"type": "string", "const": "mm"},
            "parts": {
                "type": "array",
                "minItems": 1,
                "maxItems": 100,
                "items": {"$ref": "#/$defs/Part"},
            },
            "keepouts": {
                "type": "array",
                "maxItems": 100,
                "items": {"$ref": "#/$defs/Keepout"},
            },
            "sweeps": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/Sweep"},
            },
            "assembly": {"$ref": "#/$defs/Assembly"},
            "fasteners": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/Fastener"},
            },
            "materials": {
                "type": "array",
                "maxItems": 100,
                "items": {"$ref": "#/$defs/Material"},
            },
            "snap_fits": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/SnapFit"},
            },
            "connectors": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/Connector"},
            },
            "joints": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/Joint"},
            },
            "strap_holes": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/StrapHole"},
            },
            "tolerances": {
                "type": "array",
                "maxItems": 1000,
                "items": {"$ref": "#/$defs/ToleranceFit"},
            },
            "analyses": {"$ref": "#/$defs/Analyses"},
            "policy": {"$ref": "#/$defs/Policy"},
        },
        "$defs": {
            "Identifier": {"type": "string", "pattern": _ID_PATTERN},
            "Axis": {"type": "string", "enum": ["x", "y", "z"]},
            "Direction": {
                "type": "string",
                "enum": ["minus_x", "plus_x", "minus_y", "plus_y", "minus_z", "plus_z"],
            },
            "Role": {"type": "string", "enum": ["base", "wall", "mount", "rib", "generic"]},
            "Operation": {"type": "string", "enum": ["add", "cut"]},
            "Rule": {"type": "string", "enum": _RULES},
            "Vec2": _vec(2),
            "Vec3": _vec(3),
            "PositiveVec2": _vec(2, min_val=0.001, max_val=1e6),
            "Distance": {
                "oneOf": [
                    {"type": "number", "exclusiveMinimum": 0.0, "maximum": 2e6},
                    {"type": "string", "const": "exit"},
                ]
            },
            "BoxShape": {
                "type": "object",
                "additionalProperties": False,
                "required": ["kind", "min", "max"],
                "properties": {
                    "kind": {"const": "box"},
                    "min": {"$ref": "#/$defs/Vec3"},
                    "max": {"$ref": "#/$defs/Vec3"},
                },
            },
            "CylinderShape": {
                "type": "object",
                "additionalProperties": False,
                "required": ["kind", "axis", "center", "radius", "span"],
                "properties": {
                    "kind": {"const": "cylinder"},
                    "axis": {"$ref": "#/$defs/Axis"},
                    "center": {"$ref": "#/$defs/Vec2"},
                    "radius": {"type": "number", "minimum": 0.0005, "maximum": 1e6},
                    "span": {"$ref": "#/$defs/Vec2"},
                },
            },
            "FilletShape": {
                "type": "object",
                "additionalProperties": False,
                "required": ["kind", "axis", "edge", "radius", "span", "toward"],
                "properties": {
                    "kind": {"const": "fillet"},
                    "axis": {"$ref": "#/$defs/Axis"},
                    "edge": {"$ref": "#/$defs/Vec2"},
                    "radius": {"type": "number", "minimum": 0.001, "maximum": 1e6},
                    "span": {"$ref": "#/$defs/Vec2"},
                    "toward": {
                        "type": "array",
                        "items": {"$ref": "#/$defs/Direction"},
                        "minItems": 2,
                        "maxItems": 2,
                    },
                },
            },
            "ChamferShape": {
                "type": "object",
                "additionalProperties": False,
                "required": ["kind", "axis", "edge", "distances", "span", "toward"],
                "properties": {
                    "kind": {"const": "chamfer"},
                    "axis": {"$ref": "#/$defs/Axis"},
                    "edge": {"$ref": "#/$defs/Vec2"},
                    "distances": {"$ref": "#/$defs/PositiveVec2"},
                    "span": {"$ref": "#/$defs/Vec2"},
                    "toward": {
                        "type": "array",
                        "items": {"$ref": "#/$defs/Direction"},
                        "minItems": 2,
                        "maxItems": 2,
                    },
                },
            },
            "Shape": {
                "oneOf": [
                    {"$ref": "#/$defs/BoxShape"},
                    {"$ref": "#/$defs/CylinderShape"},
                    {"$ref": "#/$defs/FilletShape"},
                    {"$ref": "#/$defs/ChamferShape"},
                ]
            },
            "SweepShape": {
                "oneOf": [
                    {"$ref": "#/$defs/BoxShape"},
                    {"$ref": "#/$defs/CylinderShape"},
                ]
            },
            "Feature": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "role", "operation", "shape"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "role": {"$ref": "#/$defs/Role"},
                    "operation": {"$ref": "#/$defs/Operation"},
                    "shape": {"$ref": "#/$defs/Shape"},
                    "rotation": {"$ref": "#/$defs/Rotation"},
                },
            },
            "Rotation": {
                "type": "object",
                "additionalProperties": False,
                "required": ["axis", "angle_deg", "pivot"],
                "properties": {
                    "axis": {"$ref": "#/$defs/Axis"},
                    "angle_deg": {"type": "number", "minimum": -360, "maximum": 360},
                    "pivot": _vec(3),
                },
            },
            "Orientation": {
                "type": "object",
                "additionalProperties": False,
                "properties": {
                    "up": {"$ref": "#/$defs/Direction", "default": "plus_z"},
                    "turn_deg": {"type": "number", "minimum": 0.0, "exclusiveMaximum": 360.0, "default": 0.0},
                    "tilt_deg": {"type": "number", "minimum": 0.0, "maximum": 90.0, "default": 0.0},
                },
            },
            "Process": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "min_wall_mm", "overhang_angle_deg", "bridge_max_mm"],
                        "properties": {
                            "kind": {"const": "fdm"},
                            "min_wall_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "overhang_angle_deg": {"type": "number", "minimum": 0.0, "maximum": 89.0},
                            "bridge_max_mm": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                            "max_support_ratio": {"type": "number", "minimum": 0.0, "maximum": 10.0},
                            "min_support_access_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "min_bed_area_mm2": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e8},
                        },
                    },
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "min_wall_mm", "overhang_angle_deg", "bridge_max_mm", "min_drain_mm"],
                        "properties": {
                            "kind": {"const": "resin"},
                            "min_wall_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "overhang_angle_deg": {"type": "number", "minimum": 0.0, "maximum": 89.0},
                            "bridge_max_mm": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                            "min_drain_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "max_support_ratio": {"type": "number", "minimum": 0.0, "maximum": 10.0},
                            "min_support_access_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "min_bed_area_mm2": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e8},
                        },
                    },
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "min_wall_mm", "tool_diameter_mm", "tool_length_mm"],
                        "properties": {
                            "kind": {"const": "milling"},
                            "min_wall_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "tool_diameter_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "tool_length_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "additional_setups": {
                                "type": "array",
                                "maxItems": 5,
                                "items": {"$ref": "#/$defs/Orientation"},
                            },
                        },
                    },
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "min_wall_mm", "max_wall_mm"],
                        "properties": {
                            "kind": {"const": "molding"},
                            "min_wall_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                            "max_wall_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0},
                        },
                    },
                ]
            },
            "ManufacturingPlan": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "process", "source"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "process": {"$ref": "#/$defs/Process"},
                    "orientation": {"$ref": "#/$defs/Orientation"},
                    "material": {"$ref": "#/$defs/Identifier"},
                    "source": {"type": "string", "minLength": 1, "maxLength": 256},
                },
            },
            "Part": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "features", "manufacturing", "adopted"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "features": {"type": "array", "minItems": 1, "items": {"$ref": "#/$defs/Feature"}},
                    "material": {"$ref": "#/$defs/Identifier"},
                    "manufacturing": {
                        "type": "array",
                        "minItems": 1,
                        "maxItems": 16,
                        "items": {"$ref": "#/$defs/ManufacturingPlan"},
                    },
                    "adopted": {"$ref": "#/$defs/Identifier"},
                },
            },
            "Clearance": {
                "type": "object",
                "additionalProperties": False,
                "required": ["default"],
                "properties": {
                    "default": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "minus_x": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "plus_x": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "minus_y": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "plus_y": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "minus_z": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "plus_z": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                },
            },
            "Keepout": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "shape", "clearance_mm"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "shape": {"$ref": "#/$defs/BoxShape"},
                    "clearance_mm": {"$ref": "#/$defs/Clearance"},
                    "attached_to": {"$ref": "#/$defs/Identifier"},
                },
            },
            "Sweep": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "direction", "distance_mm"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "shape": {"$ref": "#/$defs/SweepShape"},
                    "keepout": {"$ref": "#/$defs/Identifier"},
                    "direction": {"$ref": "#/$defs/Direction"},
                    "distance_mm": {"$ref": "#/$defs/Distance"},
                    "after_step": {"$ref": "#/$defs/Identifier"},
                },
            },
            "Move": {
                "type": "object",
                "additionalProperties": False,
                "required": ["direction", "distance_mm"],
                "properties": {
                    "direction": {"$ref": "#/$defs/Direction"},
                    "distance_mm": {"$ref": "#/$defs/Distance"},
                },
            },
            "Step": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "parts", "path"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "parts": {"type": "array", "minItems": 1, "items": {"$ref": "#/$defs/Identifier"}},
                    "path": {"type": "array", "minItems": 1, "maxItems": 16, "items": {"$ref": "#/$defs/Move"}},
                    "fit_clearance_mm": {"type": "number", "minimum": 0.0, "maximum": 100.0},
                },
            },
            "Assembly": {
                "type": "object",
                "additionalProperties": False,
                "properties": {
                    "fit_clearance_mm": {"type": "number", "minimum": 0.0, "maximum": 100.0, "default": 0.0},
                    "steps": {"type": "array", "maxItems": 100, "items": {"$ref": "#/$defs/Step"}},
                },
            },
            "Screw": {
                "type": "object",
                "additionalProperties": False,
                "required": ["length_mm", "major_mm", "head_mm"],
                "properties": {
                    "length_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "major_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "head_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                },
            },
            "Anchor": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "pilot_mm"],
                        "properties": {
                            "kind": {"const": "self_tapping"},
                            "pilot_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                        },
                    },
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "hole_mm", "length_mm"],
                        "properties": {
                            "kind": {"const": "insert"},
                            "hole_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                            "length_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                        },
                    },
                ]
            },
            "Release": {
                "type": "object",
                "additionalProperties": False,
                "properties": {"after_step": {"$ref": "#/$defs/Identifier"}},
            },
            "Fastener": {
                "type": "object",
                "additionalProperties": False,
                "required": [
                    "id", "base", "clamp", "direction", "center", "seat_mm", "joint_mm",
                    "screw", "through_mm", "anchor", "min_engagement_mm", "min_boss_wall_mm",
                ],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "base": {"$ref": "#/$defs/Identifier"},
                    "clamp": {"type": "array", "items": {"$ref": "#/$defs/Identifier"}},
                    "direction": {"$ref": "#/$defs/Direction"},
                    "center": {"$ref": "#/$defs/Vec2"},
                    "seat_mm": {"type": "number", "minimum": -1e6, "maximum": 1e6},
                    "joint_mm": {"type": "number", "minimum": -1e6, "maximum": 1e6},
                    "screw": {"$ref": "#/$defs/Screw"},
                    "through_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "anchor": {"$ref": "#/$defs/Anchor"},
                    "min_engagement_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "min_boss_wall_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "release": {"$ref": "#/$defs/Release"},
                    "clamp_keepouts": {"type": "array", "items": {"$ref": "#/$defs/Identifier"}},
                },
            },
            "Elastic": {
                "type": "object",
                "additionalProperties": False,
                "required": ["youngs_modulus_mpa", "poisson_ratio"],
                "properties": {
                    "youngs_modulus_mpa": {"type": "number", "minimum": 0.001, "maximum": 1e7},
                    "poisson_ratio": {"type": "number", "minimum": 0.0, "exclusiveMaximum": 0.5},
                },
            },
            "Material": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "name", "source"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "name": {"type": "string", "minLength": 1, "maxLength": 256},
                    "source": {"type": "string", "minLength": 1, "maxLength": 256},
                    "allowable_strain": {"type": "number", "exclusiveMinimum": 0.0, "exclusiveMaximum": 1.0},
                    "elastic": {"$ref": "#/$defs/Elastic"},
                    "allowable_stress_mpa": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "interlayer_allowable_stress_mpa": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "thermal_conductivity_w_per_mk": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "density_kg_per_m3": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "thermal_expansion_per_k": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 0.1},
                },
            },
            "SnapFit": {
                "type": "object",
                "additionalProperties": False,
                "required": [
                    "id", "part", "beam", "hook", "length_direction",
                    "deflection", "deflection_mm", "mate", "step",
                ],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "beam": {"$ref": "#/$defs/Identifier"},
                    "hook": {"$ref": "#/$defs/Identifier"},
                    "hook_features": {
                        "type": "array", "maxItems": 16, "uniqueItems": True,
                        "items": {"$ref": "#/$defs/Identifier"},
                    },
                    "length_direction": {"$ref": "#/$defs/Direction"},
                    "deflection": {"$ref": "#/$defs/Direction"},
                    "deflection_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "mate": {"$ref": "#/$defs/Identifier"},
                    "step": {"$ref": "#/$defs/Identifier"},
                },
            },
            "PlugSource": {
                "type": "object",
                "additionalProperties": False,
                "required": ["kind", "reference"],
                "properties": {
                    "kind": {"type": "string", "enum": ["datasheet", "measured", "other"]},
                    "reference": {"type": "string", "minLength": 1, "maxLength": 500},
                },
            },
            "Connector": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "part", "opening", "sweep", "plug_mm", "clearance_mm", "source"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "opening": {"$ref": "#/$defs/Identifier"},
                    "sweep": {"$ref": "#/$defs/Identifier"},
                    "plug_mm": {"$ref": "#/$defs/PositiveVec2"},
                    "clearance_mm": {"type": "number", "minimum": 0.0, "maximum": 1000.0},
                    "source": {"$ref": "#/$defs/PlugSource"},
                },
            },
            "Region": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind"],
                        "properties": {"kind": {"const": "surface"}},
                    },
                    {"$ref": "#/$defs/BoxShape"},
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "id"],
                        "properties": {
                            "kind": {"type": "string", "enum": ["fastener", "keepout", "connector"]},
                            "id": {"$ref": "#/$defs/Identifier"},
                        },
                    },
                ]
            },
            "Force": {
                "type": "object",
                "additionalProperties": False,
                "required": ["region", "newtons"],
                "properties": {
                    "region": {"$ref": "#/$defs/Region"},
                    "newtons": {"$ref": "#/$defs/Vec3"},
                },
            },
            "StructuralCase": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "part", "supports", "safety_factor"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "supports": {"type": "array", "minItems": 1, "maxItems": 100, "items": {"$ref": "#/$defs/Region"}},
                    "forces": {"type": "array", "maxItems": 100, "items": {"$ref": "#/$defs/Force"}},
                    "acceleration_m_per_s2": {"$ref": "#/$defs/Vec3"},
                    "thermal_case": {"$ref": "#/$defs/Identifier"},
                    "reference_temperature_c": {"type": "number", "minimum": -273.15, "maximum": 2000.0},
                    "safety_factor": {"type": "number", "minimum": 1.0, "maximum": 100.0},
                    "max_deflection_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1000.0},
                    "voxel_mm": {"type": "number", "minimum": 0.01, "maximum": 10.0},
                },
            },
            "HeatInput": {
                "type": "object",
                "additionalProperties": False,
                "required": ["region", "watts"],
                "properties": {
                    "region": {"$ref": "#/$defs/Region"},
                    "watts": {"type": "number", "minimum": 0.0, "maximum": 1e6},
                },
            },
            "FixedTemperature": {
                "type": "object",
                "additionalProperties": False,
                "required": ["region", "celsius"],
                "properties": {
                    "region": {"$ref": "#/$defs/Region"},
                    "celsius": {"type": "number", "minimum": -273.15, "maximum": 1e5},
                },
            },
            "Convection": {
                "type": "object",
                "additionalProperties": False,
                "required": ["region", "h_w_per_m2k", "ambient_c"],
                "properties": {
                    "region": {"$ref": "#/$defs/Region"},
                    "h_w_per_m2k": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "ambient_c": {"type": "number", "minimum": -273.15, "maximum": 1e5},
                },
            },
            "ThermalCase": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "part", "max_temperature_c"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "max_temperature_c": {"type": "number", "minimum": -273.15, "maximum": 1e5},
                    "heat_inputs": {"type": "array", "maxItems": 100, "items": {"$ref": "#/$defs/HeatInput"}},
                    "fixed_temperatures": {
                        "type": "array",
                        "maxItems": 100,
                        "items": {"$ref": "#/$defs/FixedTemperature"},
                    },
                    "convection": {"type": "array", "maxItems": 100, "items": {"$ref": "#/$defs/Convection"}},
                    "voxel_mm": {"type": "number", "minimum": 0.01, "maximum": 10.0},
                },
            },
            "ModalCase": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "part", "supports", "min_frequency_hz"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "supports": {"type": "array", "minItems": 1, "maxItems": 100, "items": {"$ref": "#/$defs/Region"}},
                    "min_frequency_hz": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "excitation_hz": {
                        "type": "array",
                        "maxItems": 64,
                        "items": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    },
                    "min_resonance_margin": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 0.95},
                    "voxel_mm": {"type": "number", "minimum": 0.01, "maximum": 10.0},
                },
            },
            "JointKind": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "axis", "pivot", "range_deg"],
                        "properties": {
                            "kind": {"const": "revolute"},
                            "axis": {"$ref": "#/$defs/Axis"},
                            "pivot": {"$ref": "#/$defs/Vec2"},
                            "range_deg": _vec(2, min_val=-360.0, max_val=360.0),
                            "contact_radius_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                        },
                    },
                    {
                        "type": "object",
                        "additionalProperties": False,
                        "required": ["kind", "direction", "range_mm"],
                        "properties": {
                            "kind": {"const": "prismatic"},
                            "direction": {"$ref": "#/$defs/Direction"},
                            "range_mm": {"$ref": "#/$defs/Vec2"},
                        },
                    },
                ]
            },
            "Joint": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "part", "base", "kind"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "base": {"$ref": "#/$defs/Identifier"},
                    "kind": {"$ref": "#/$defs/JointKind"},
                    "clearance_mm": {"type": "number", "minimum": 0.0, "maximum": 100.0, "default": 0.0},
                },
            },
            "StrapHole": {
                "type": "object",
                "additionalProperties": False,
                "required": [
                    "id", "part", "axis", "center", "bore_mm", "span",
                    "pull_direction", "pull_newtons", "safety_factor",
                ],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "axis": {"$ref": "#/$defs/Axis"},
                    "center": {"$ref": "#/$defs/Vec2"},
                    "bore_mm": {"type": "number", "minimum": 0.5, "maximum": 1000.0},
                    "span": {"$ref": "#/$defs/Vec2"},
                    "pull_direction": {"$ref": "#/$defs/Direction"},
                    "pull_newtons": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "safety_factor": {"type": "number", "minimum": 1.0, "maximum": 100.0},
                },
            },
            "ToleranceFit": {
                "type": "object",
                "additionalProperties": False,
                "required": [
                    "id", "part", "nominal_dimension_mm", "nominal_gap_mm",
                    "part_tolerance_mm", "mate_tolerance_mm", "min_gap_mm", "source",
                ],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "part": {"$ref": "#/$defs/Identifier"},
                    "mate": {"$ref": "#/$defs/Identifier"},
                    "part_is_outer": {"type": "boolean", "default": True},
                    "nominal_dimension_mm": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e6},
                    "nominal_gap_mm": {"type": "number", "minimum": -1000.0, "maximum": 1000.0},
                    "part_tolerance_mm": {"type": "number", "minimum": 0.0, "maximum": 100.0},
                    "mate_tolerance_mm": {"type": "number", "minimum": 0.0, "maximum": 100.0},
                    "min_gap_mm": {"type": "number", "minimum": -1000.0, "maximum": 1000.0},
                    "max_gap_mm": {"type": "number", "minimum": -1000.0, "maximum": 1000.0},
                    "reference_temperature_c": {"type": "number", "minimum": -273.15, "maximum": 2000.0},
                    "operating_temperature_c": {"type": "number", "minimum": -273.15, "maximum": 2000.0},
                    "thermal_case": {"$ref": "#/$defs/Identifier"},
                    "mate_thermal_expansion_per_k": {"type": "number", "minimum": 0.0, "maximum": 0.1},
                    "source": {"type": "string", "minLength": 1, "maxLength": 500},
                },
            },
            "Payload": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "mass_g", "center"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "mass_g": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 1e9},
                    "center": {"$ref": "#/$defs/Vec3"},
                },
            },
            "StabilityCase": {
                "type": "object",
                "additionalProperties": False,
                "required": ["id", "parts", "min_tip_angle_deg"],
                "properties": {
                    "id": {"$ref": "#/$defs/Identifier"},
                    "parts": {"type": "array", "minItems": 1, "maxItems": 100, "items": {"$ref": "#/$defs/Identifier"}},
                    "down": {"$ref": "#/$defs/Direction", "default": "minus_z"},
                    "min_tip_angle_deg": {"type": "number", "minimum": 0.0, "maximum": 89.0},
                    "payloads": {"type": "array", "maxItems": 100, "items": {"$ref": "#/$defs/Payload"}},
                    "voxel_mm": {"type": "number", "minimum": 0.01, "maximum": 10.0},
                },
            },
            "Analyses": {
                "type": "object",
                "additionalProperties": False,
                "properties": {
                    "structural": {
                        "type": "array",
                        "maxItems": 100,
                        "items": {"$ref": "#/$defs/StructuralCase"},
                    },
                    "thermal": {
                        "type": "array",
                        "maxItems": 100,
                        "items": {"$ref": "#/$defs/ThermalCase"},
                    },
                    "modal": {
                        "type": "array",
                        "maxItems": 100,
                        "items": {"$ref": "#/$defs/ModalCase"},
                    },
                    "stability": {
                        "type": "array",
                        "maxItems": 100,
                        "items": {"$ref": "#/$defs/StabilityCase"},
                    },
                },
            },
            "Policy": {
                "type": "object",
                "additionalProperties": False,
                "required": ["min_feature_mm", "required"],
                "properties": {
                    "min_feature_mm": {"type": "number", "minimum": 0.001, "maximum": 1000.0},
                    "mesh_volume_tolerance": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.01},
                    "voxel_mm": {"type": "number", "minimum": 0.01, "maximum": 10.0, "default": 0.2},
                    "min_neck_mm": {"type": "number", "minimum": 0.01, "maximum": 1000.0, "default": 1.2},
                    "required": {"type": "array", "items": {"$ref": "#/$defs/Rule"}, "uniqueItems": True},
                },
            },
        },
    }
