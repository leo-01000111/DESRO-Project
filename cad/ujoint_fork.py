"""Parametric universal-joint fork (yoke) for the DESRO Schonflies-motion generator.

Run from the repo root:
    Windows: .venv\\Scripts\\python.exe cad/ujoint_fork.py
    macOS:   .venv/bin/python cad/ujoint_fork.py
Writes cad/out/ujoint_fork.step (units: mm).

Frame: the hub axis is +Z (it carries the link/shaft), the cross-pin axis is +X.
"""
from pathlib import Path

import cadquery as cq

# ---- parameters (mm) ------------------------------------------------------
P = dict(
    hub_d=20.0,       # hub outer diameter
    hub_len=14.0,     # hub length along Z
    bore_d=8.0,       # shaft / link bore
    prong_t=5.0,      # prong thickness (along X)
    prong_w=16.0,     # prong width (along Y), also the diameter of the rounded tip
    prong_h=20.0,     # hub top to pin axis
    gap=14.0,         # clear gap between prongs (fits the cross body)
    pin_d=5.0,        # cross-pin hole diameter
)


def make_fork(p=P):
    pin_z = p["hub_len"] + p["prong_h"]

    hub = (
        cq.Workplane("XY")
        .circle(p["hub_d"] / 2)
        .extrude(p["hub_len"])
        .faces("<Z").workplane()
        .hole(p["bore_d"], p["hub_len"] - 2.0)   # blind bore from the bottom
    )

    def prong(x_sign):
        x0 = x_sign * (p["gap"] / 2) if x_sign > 0 else -(p["gap"] / 2 + p["prong_t"])
        # profile in the YZ plane: rectangle + round tip, extruded along X
        wp = cq.Workplane("YZ", origin=(x0, 0, 0))
        body = wp.center(0, (p["hub_len"] - 1.0 + pin_z) / 2).rect(
            p["prong_w"], pin_z - p["hub_len"] + 1.0
        ).extrude(p["prong_t"])
        tip = cq.Workplane("YZ", origin=(x0, 0, 0)).center(0, pin_z).circle(
            p["prong_w"] / 2
        ).extrude(p["prong_t"])
        return body.union(tip)

    fork = hub.union(prong(+1)).union(prong(-1))

    # base web between the prongs so they don't stand on the hub's edge only
    web_w = min(p["prong_w"], p["hub_d"])
    web = (
        cq.Workplane("XY", origin=(0, 0, p["hub_len"] - 1.0))
        .rect(p["gap"] + 2 * p["prong_t"], web_w)
        .extrude(4.0)
    )
    fork = fork.union(web)

    # cross-pin hole through both prongs along X
    pin = (
        cq.Workplane("YZ", origin=(-50, 0, 0))
        .center(0, pin_z)
        .circle(p["pin_d"] / 2)
        .extrude(100)
    )
    return fork.cut(pin)


if __name__ == "__main__":
    out = Path(__file__).parent / "out"
    out.mkdir(exist_ok=True)
    fork = make_fork()
    path = out / "ujoint_fork.step"
    cq.exporters.export(fork, str(path))
    print("wrote", path)
