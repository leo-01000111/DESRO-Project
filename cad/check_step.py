"""Re-import a STEP file and print validity, volume and bounding box; also writes an SVG preview.

Usage, from the repo root:
    Windows: .venv\\Scripts\\python.exe cad/check_step.py cad/out/part.step
    macOS:   .venv/bin/python cad/check_step.py cad/out/part.step
"""
import sys

import cadquery as cq

path = sys.argv[1]
s = cq.importers.importStep(path)
sh = s.val()
bb = sh.BoundingBox()
print("valid:", sh.isValid(), "| solids:", len(s.solids().vals()))
print("volume: %.1f mm^3" % sh.Volume())
print("bbox x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f"
      % (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax))
svg = path.rsplit(".", 1)[0] + ".svg"
cq.exporters.export(s, svg, opt={"projectionDir": (1.2, -1.6, 0.9),
                                 "showHidden": False, "width": 500, "height": 500})
print("preview:", svg)
