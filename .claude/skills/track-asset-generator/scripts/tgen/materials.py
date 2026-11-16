"""Stable material identifiers: their PBR look, their physics metadata
and where each value comes from.

Grip is relative to the surface the tire data was measured on (1.0 =
dry racing asphalt, docs/CONVENTIONS.md) and scales peak tire forces.
The road materials' grip, wet ratio and rolling resistance are apex-sim's
own estimates (crates/track/src/lib.rs, `Material::properties`); nothing
here is a measured friction coefficient of a real circuit, and the
package says so (`physics.source`).

`code` is the byte stored per cell in the physics surface: never renumber
a material, only add.
"""

SIM = "apex-sim estimate (crates/track Material::properties, wet_ratio)"
EST = "track-gen estimate (no measurement)"

MATERIALS = {
    "asphalt": {"code": 1, "pbr": {"base_color": [0.055, 0.055, 0.06], "roughness": 0.82, "metallic": 0.0, "texture": "asphalt"},
                "physics": {"grip_dry": 1.0, "wet_ratio": 0.70, "rolling_resistance": 0.0, "roughness_scale": 1.0, "takes_rubber": True,
                            "drainage": "crossfall", "macrotexture_mm": None, "source": SIM}, "collision": "road"},
    "line_paint": {"code": 2, "pbr": {"base_color": [0.80, 0.80, 0.78], "roughness": 0.55, "metallic": 0.0, "texture": None},
                   "physics": {"grip_dry": 0.9, "wet_ratio": 0.58, "rolling_resistance": 0.0, "roughness_scale": 1.0, "takes_rubber": True,
                               "drainage": "crossfall", "source": SIM}, "collision": "road"},
    "kerb": {"code": 3, "pbr": {"base_color": [0.70, 0.05, 0.04], "roughness": 0.55, "metallic": 0.0, "texture": "kerb"},
             "physics": {"grip_dry": 0.85, "wet_ratio": 0.50 / 0.85, "rolling_resistance": 0.0, "roughness_scale": 0.5, "takes_rubber": True,
                         "drainage": "kerb", "source": SIM}, "collision": "road"},
    "grass": {"code": 4, "pbr": {"base_color": [0.13, 0.22, 0.06], "roughness": 0.95, "metallic": 0.0, "texture": "grass"},
              "physics": {"grip_dry": 0.55, "wet_ratio": 0.30 / 0.55, "rolling_resistance": 0.04, "roughness_scale": 8.0, "takes_rubber": False,
                          "drainage": "soil", "source": SIM}, "collision": "ground"},
    "gravel": {"code": 5, "pbr": {"base_color": [0.25, 0.215, 0.16], "roughness": 0.95, "metallic": 0.0, "texture": "gravel"},
               "physics": {"grip_dry": 0.45, "wet_ratio": 0.40 / 0.45, "rolling_resistance": 0.25, "roughness_scale": 5.0, "takes_rubber": False,
                           "drainage": "free-draining", "source": SIM}, "collision": "ground"},
    "runoff_asphalt": {"code": 6, "pbr": {"base_color": [0.075, 0.075, 0.08], "roughness": 0.85, "metallic": 0.0, "texture": "asphalt"},
                       "physics": {"grip_dry": 0.95, "wet_ratio": 0.70, "rolling_resistance": 0.0, "roughness_scale": 1.0, "takes_rubber": True,
                                   "drainage": "crossfall", "source": SIM}, "collision": "road"},
    "pit_asphalt": {"code": 7, "pbr": {"base_color": [0.07, 0.07, 0.075], "roughness": 0.85, "metallic": 0.0, "texture": "asphalt"},
                    "physics": {"grip_dry": 0.95, "wet_ratio": 0.70, "rolling_resistance": 0.0, "roughness_scale": 1.0, "takes_rubber": True,
                                "drainage": "crossfall", "source": EST + ": as paved run-off"}, "collision": "road"},
    "terrain": {"code": 8, "pbr": {"base_color": [0.16, 0.24, 0.08], "roughness": 0.95, "metallic": 0.0, "texture": "grass"},
                "physics": {"grip_dry": 0.55, "wet_ratio": 0.30 / 0.55, "rolling_resistance": 0.04, "roughness_scale": 8.0, "takes_rubber": False,
                            "drainage": "soil", "source": SIM + ": as grass"}, "collision": "ground"},
    "dirt": {"code": 9, "pbr": {"base_color": [0.22, 0.17, 0.11], "roughness": 0.95, "metallic": 0.0, "texture": "dirt"},
             "physics": {"grip_dry": 0.5, "wet_ratio": 0.6, "rolling_resistance": 0.06, "roughness_scale": 6.0, "takes_rubber": False,
                         "drainage": "soil", "source": EST}, "collision": "ground"},
    "concrete": {"code": 10, "pbr": {"base_color": [0.55, 0.55, 0.52], "roughness": 0.8, "metallic": 0.0, "texture": "concrete"},
                 "physics": {"grip_dry": 0.9, "wet_ratio": 0.7, "rolling_resistance": 0.0, "roughness_scale": 1.0, "takes_rubber": True,
                             "drainage": "crossfall", "source": EST}, "collision": "barrier"},
    "barrier_steel": {"code": 20, "pbr": {"base_color": [0.62, 0.63, 0.65], "roughness": 0.35, "metallic": 1.0, "texture": None},
                      "physics": {"source": EST, "restitution": 0.2, "stiffness_class": "guard_rail"}, "collision": "barrier"},
    "tyre_rubber": {"code": 21, "pbr": {"base_color": [0.03, 0.03, 0.03], "roughness": 0.9, "metallic": 0.0, "texture": "tyre"},
                    "physics": {"source": EST, "restitution": 0.1, "stiffness_class": "tyre_wall"}, "collision": "barrier"},
    "fence_mesh": {"code": 22, "pbr": {"base_color": [0.45, 0.46, 0.47], "roughness": 0.5, "metallic": 1.0, "texture": "fence", "alpha_mode": "MASK"},
                   "physics": {"source": EST, "restitution": 0.05, "stiffness_class": "catch_fence"}, "collision": "barrier"},
    "building_wall": {"code": 30, "pbr": {"base_color": [0.72, 0.72, 0.70], "roughness": 0.85, "metallic": 0.0, "texture": "concrete"},
                      "physics": {"source": EST}, "collision": "building"},
    "building_roof": {"code": 31, "pbr": {"base_color": [0.20, 0.21, 0.23], "roughness": 0.7, "metallic": 0.3, "texture": None},
                      "physics": {"source": EST}, "collision": "building"},
    "glass": {"code": 32, "pbr": {"base_color": [0.10, 0.14, 0.18], "roughness": 0.08, "metallic": 0.0, "texture": None},
              "physics": {"source": EST}, "collision": "building"},
    "seat_plastic": {"code": 33, "pbr": {"base_color": [0.08, 0.20, 0.45], "roughness": 0.5, "metallic": 0.0, "texture": None},
                     "physics": {"source": EST}, "collision": "building"},
    "paint_orange": {"code": 34, "pbr": {"base_color": [0.85, 0.32, 0.03], "roughness": 0.5, "metallic": 0.0, "texture": None},
                     "physics": {"source": EST}, "collision": "building"},
    "signboard": {"code": 35, "pbr": {"base_color": [1.0, 1.0, 1.0], "roughness": 0.6, "metallic": 0.0, "texture": "boards"},
                  "physics": {"source": EST}, "collision": "building"},
    "lamp": {"code": 36, "pbr": {"base_color": [0.9, 0.9, 0.85], "roughness": 0.3, "metallic": 0.0, "texture": None, "emissive": [1.0, 0.95, 0.85]},
             "physics": {"source": EST}, "collision": "none"},
    "leaf_broad": {"code": 40, "pbr": {"base_color": [0.10, 0.20, 0.05], "roughness": 0.9, "metallic": 0.0, "texture": None},
                   "physics": {"source": EST}, "collision": "vegetation"},
    "leaf_conifer": {"code": 41, "pbr": {"base_color": [0.05, 0.13, 0.06], "roughness": 0.9, "metallic": 0.0, "texture": None},
                     "physics": {"source": EST}, "collision": "vegetation"},
    "bark": {"code": 42, "pbr": {"base_color": [0.18, 0.12, 0.08], "roughness": 0.95, "metallic": 0.0, "texture": None},
             "physics": {"source": EST}, "collision": "vegetation"},
}

BY_CODE = {m["code"]: k for k, m in MATERIALS.items()}
ROAD_MATERIALS = ["asphalt", "line_paint", "kerb", "grass", "gravel", "runoff_asphalt", "pit_asphalt"]

# The sim's run-off surfaces, by our material id.
RUNOFF_SURFACE = {"gravel": "gravel", "asphalt": "runoff_asphalt"}


def table():
    return {k: dict(v, id=k) for k, v in MATERIALS.items()}
