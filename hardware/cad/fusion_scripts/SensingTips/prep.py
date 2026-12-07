"""Prep steps for sensing_tips.py (run inside Fusion, e.g. through the Fusion MCP).

STAGE = "export": run with the owner's **Palm** design active. Read-only: copies the bodies "Finger tip (1)"
  and "Thumb tip (1)" (the owner's tip shapes, 2026-12-07) and writes them, moved into the fingertip frame
  (origin on the joint axis), to WORK/<tip>_ref_local.smt.
STAGE = "inner": run with a new, empty design active. Builds WORK/<tip>_inner1.smt: the tip block (z >= 4 mm)
  1 mm inside its surface, with a Shell feature that is deleted again afterwards.

Then run sensing_tips.py in that design (TIP finger at OFFSET_MM 0, thumb at 30). Globals: STAGE, WORK.
"""

import os

import adsk.core
import adsk.fusion

SOURCES = {"finger": "Finger tip (1)", "thumb": "Thumb tip (1)"}
AXES = {
    "finger": (-88.531, 19.03, 141.0),
    "thumb": (-143.781, 19.03, 145.15),
}  # joint axis, Palm world, mm
SKIN_T = 0.1  # cm
Z_FROM = 0.4  # cm: the shelled block starts at z 4 mm (the core joins the joint part from z 5)

tbm = adsk.fusion.TemporaryBRepManager.get()


def export(work):
    app = adsk.core.Application.get()
    doc = app.activeDocument
    assert doc.name == "Palm", doc.name
    d = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    for key, name in SOURCES.items():
        t = tbm.copy(d.rootComponent.bRepBodies.itemByName(name))
        m = adsk.core.Matrix3D.create()
        a = AXES[key]
        m.translation = adsk.core.Vector3D.create(-a[0] / 10, -a[1] / 10, -a[2] / 10)
        tbm.transform(t, m)
        tbm.exportToFile([t], os.path.join(work, key + "_ref_local.smt"))
        print(key, "volume cm3", round(t.volume, 4))


def inner(work):
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = d.rootComponent
    for key in SOURCES:
        ref = tbm.createFromFile(os.path.join(work, key + "_ref_local.smt")).item(0)
        zone = tbm.copy(ref)
        obb = adsk.core.OrientedBoundingBox3D.create(
            adsk.core.Point3D.create(0, 0, (Z_FROM + 6) / 2),
            adsk.core.Vector3D.create(1, 0, 0),
            adsk.core.Vector3D.create(0, 1, 0),
            6,
            6,
            6 - Z_FROM,
        )
        tbm.booleanOperation(
            zone, tbm.createBox(obb), adsk.fusion.BooleanTypes.IntersectionBooleanType
        )
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(zone, bf)
        bf.finishEdit()
        body = root.bRepBodies.item(root.bRepBodies.count - 1)
        coll = adsk.core.ObjectCollection.create()
        coll.add(body)
        si = root.features.shellFeatures.createInput(coll, False)
        si.insideThickness = adsk.core.ValueInput.createByReal(SKIN_T)
        sf = root.features.shellFeatures.add(si)
        shelled = tbm.copy(sf.bodies.item(0))
        inn = tbm.copy(zone)
        tbm.booleanOperation(inn, shelled, adsk.fusion.BooleanTypes.DifferenceBooleanType)
        tbm.exportToFile([inn], os.path.join(work, key + "_inner1.smt"))
        sf.deleteMe()
        bf.deleteMe()
        print(key, "inner volume mm3", round(inn.volume * 1000, 1), "lumps", inn.lumps.count)


def run(_context: str):
    {"export": export, "inner": inner}[STAGE](WORK)  # noqa: F821
