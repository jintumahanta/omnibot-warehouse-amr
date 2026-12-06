"""
OmniBot.py : Fusion 360 script that builds the complete holonomic omni-wheel robot
in one run, from omni_spec.py (same folder).

What it does
  1. New design, millimetre display units.
  2. Builds 33 components / 209 bodies: chassis, 4 drive corners (motor, bracket,
     cradle, omni wheel with 16 rollers on steel axle pins held by hub lugs, and coupler), battery, motor drivers, fuse,
     E-stop relay, Raspberry Pi 5, ESP32, buck converter, power switch, E-stop, IMU, LiDAR on its
     mount, front status LED.
  3. Colours every body.
  4. Grounds the chassis, locks the non-rotating parts in a rigid group and adds a
     revolute joint on each wheel (drag a wheel to spin it).
  5. Checks: volume and centre of mass of every component against the analysis
     model (expected.json), and an interference check between all components.
  6. Exports STEP + .f3d + 4 PNG views + a JSON report to the "exports" folder next to
     this script, and tries to save the design to your active Fusion project.

Fusion works internally in centimetres, so every length from the spec (metres) is x100.
"""
import adsk.core
import adsk.fusion
import traceback
import os
import sys
import json
import math
import importlib

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import omni_spec as S  # noqa: E402

CM = 100.0
VOL_TOL = 0.02          # 2 % volume tolerance (reference values are Monte Carlo, ~0.3 % noise)
COM_TOL_CM = 0.15       # 1.5 mm centre-of-mass tolerance


# --------------------------------------------------------------------------- helpers
def P3(v):
    return adsk.core.Point3D.create(v[0] * CM, v[1] * CM, v[2] * CM)


def V3(v):
    return adsk.core.Vector3D.create(v[0], v[1], v[2])


def frame_matrix(part):
    m = adsk.core.Matrix3D.create()
    x, y, z = part["axes"]
    m.setWithCoordinateSystem(P3(part["origin"]), V3(x), V3(y), V3(z))
    return m


def temp_shape(tbm, sh):
    if sh["k"] == "and":
        b = temp_shape(tbm, sh["parts"][0])
        for q in sh["parts"][1:]:
            tbm.booleanOperation(b, temp_shape(tbm, q), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return b
    if sh["k"] == "box":
        d = sh["d"]
        obb = adsk.core.OrientedBoundingBox3D.create(P3(sh["c"]), V3(sh["xd"]), V3(sh["yd"]),
                                                     d[0] * CM, d[1] * CM, d[2] * CM)
        return tbm.createBox(obb)
    if sh["k"] == "cyl":
        return tbm.createCylinderOrCone(P3(sh["p1"]), sh["r1"] * CM, P3(sh["p2"]), sh["r2"] * CM)
    if sh["k"] == "oct":
        f, t = sh["f"] * CM, sh["t"] * CM
        s = math.sqrt(0.5)
        b1 = tbm.createBox(adsk.core.OrientedBoundingBox3D.create(P3(sh["c"]), V3((1, 0, 0)), V3((0, 1, 0)), f, f, t))
        b2 = tbm.createBox(adsk.core.OrientedBoundingBox3D.create(P3(sh["c"]), V3((s, s, 0)), V3((-s, s, 0)), f, f, t))
        tbm.booleanOperation(b1, b2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return b1
    raise ValueError("unknown shape " + str(sh["k"]))


def temp_bodies(tbm, b, warn, label):
    """Union of the add-shapes minus the cut-shapes. Returns a list of temporary bodies."""
    pieces = [temp_shape(tbm, s) for s in b["add"]]
    main, extra = pieces[0], []
    for p in pieces[1:]:
        if not tbm.booleanOperation(main, p, adsk.fusion.BooleanTypes.UnionBooleanType):
            extra.append(p)
            warn.append("%s: union failed, kept as a separate body" % label)
    for c in b["cut"]:
        if not tbm.booleanOperation(main, temp_shape(tbm, c), adsk.fusion.BooleanTypes.DifferenceBooleanType):
            warn.append("%s: a hole/cut failed" % label)
    return [main] + extra


def find_appearance_base(app):
    libs = app.materialLibraries
    lib = None
    for i in range(libs.count):
        L = libs.item(i)
        if "appearance" in L.name.lower():
            lib = L
            break
    if lib is None:
        return None
    for nm in ("Plastic - Matte (Yellow)", "Plastic - Glossy (Yellow)", "Paint - Enamel Glossy (Yellow)"):
        try:
            a = lib.appearances.itemByName(nm)
            if a:
                return a
        except Exception:
            pass
    for i in range(min(lib.appearances.count, 500)):
        a = lib.appearances.item(i)
        try:
            if a.appearanceProperties.itemByName("Color"):
                return a
        except Exception:
            pass
    return None


def make_appearances(app, design, warn):
    out = {}
    try:
        base = find_appearance_base(app)
        if base is None:
            warn.append("colours skipped: no appearance library found")
            return out
        for key, rgb in S.PALETTE.items():
            name = "OmniBot " + key
            ap = design.appearances.itemByName(name)
            if not ap:
                ap = design.appearances.addByCopy(base, name)
            cp = adsk.core.ColorProperty.cast(ap.appearanceProperties.itemByName("Color"))
            if cp:
                cp.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
            out[key] = ap
    except Exception as e:
        warn.append("colours: " + str(e))
    return out


def build_part(root, tbm, part, appearances, warn):
    occ = root.occurrences.addNewComponent(frame_matrix(part))
    comp = occ.component
    comp.name = part["name"]
    try:
        comp.description = part["note"]
    except Exception:
        pass

    specs = []          # (name, colour, temp body)
    used = set()
    for b in part["bodies"]:
        for k, tb in enumerate(temp_bodies(tbm, b, warn, part["name"] + "/" + b["name"])):
            nm = b["name"] if k == 0 else "%s_%d" % (b["name"], k)
            while nm in used:
                nm += "_x"
            used.add(nm)
            specs.append((nm, b["color"], tb))

    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    try:
        for nm, col, tb in specs:
            comp.bRepBodies.add(tb, bf)
    finally:
        bf.finishEdit()
    try:
        bf.name = part["name"] + " geometry"
    except Exception:
        pass

    n = comp.bRepBodies.count
    if n != len(specs):
        warn.append("%s: expected %d bodies, Fusion has %d" % (part["name"], len(specs), n))
    for i in range(min(n, len(specs))):
        body = comp.bRepBodies.item(i)
        nm, col, _ = specs[i]
        try:
            body.name = nm
        except Exception:
            pass
        ap = appearances.get(col)
        if ap:
            try:
                body.appearance = ap
            except Exception:
                pass
    return occ


def physical(occ):
    try:
        pp = occ.getPhysicalProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy)
    except Exception:
        pp = occ.physicalProperties
    c = pp.centerOfMass
    return float(pp.volume), (float(c.x), float(c.y), float(c.z))


def circle_edge(occ, body_name, radius_m):
    r = radius_m * CM
    comp = occ.component
    for i in range(comp.bRepBodies.count):
        b = comp.bRepBodies.item(i)
        if b.name != body_name:
            continue
        for e in b.edges:
            c = adsk.core.Circle3D.cast(e.geometry)
            if c and abs(c.radius - r) < 1e-3:
                return e.createForAssemblyContext(occ)
    return None


def add_wheel_joint(root, wheel_occ, motor_occ, name):
    edge = circle_edge(wheel_occ, "coupler", 0.008)
    if edge is None:
        raise RuntimeError("coupler edge not found")
    geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
    inp = root.asBuiltJoints.createInput(wheel_occ, motor_occ, geo)
    inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    j = root.asBuiltJoints.add(inp)
    j.name = name
    return j


def set_view(app, eye, up):
    vp = app.activeViewport
    cam = vp.camera
    cam.target = adsk.core.Point3D.create(0, 0, 8)
    cam.eye = adsk.core.Point3D.create(eye[0], eye[1], eye[2])
    cam.upVector = adsk.core.Vector3D.create(up[0], up[1], up[2])
    cam.isSmoothTransition = False
    cam.isFitView = True
    vp.camera = cam
    vp.refresh()
    adsk.doEvents()
    return vp


# --------------------------------------------------------------------------- main
def run(context):
    ui = None
    progress = None
    try:
        importlib.reload(S)
        app = adsk.core.Application.get()
        ui = app.userInterface
        warn = []

        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        try:
            design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        except Exception:
            pass
        root = design.rootComponent
        tbm = adsk.fusion.TemporaryBRepManager.get()
        appearances = make_appearances(app, design, warn)

        parts = [p for p in S.build_parts() if p["bodies"]]
        try:
            progress = ui.createProgressDialog()
            progress.isCancelButtonShown = False
            progress.show("OmniBot", "Building part %v of %m ...", 0, len(parts), 1)
        except Exception:
            progress = None

        occs = {}
        for i, p in enumerate(parts):
            occs[p["name"]] = build_part(root, tbm, p, appearances, warn)
            if progress:
                progress.progressValue = i + 1
                adsk.doEvents()
        if progress:
            progress.message = "Joints, checks and exports ..."
            adsk.doEvents()

        # ---- ground + rigid group + wheel joints --------------------------------------
        n_joints = 0
        try:
            occs["bottom_plate"].isGrounded = True
        except Exception as e:
            warn.append("ground: " + str(e))
        try:
            coll = adsk.core.ObjectCollection.create()
            for nm, o in occs.items():
                if not nm.startswith("wheel_"):
                    coll.add(o)
            rg = root.rigidGroups.add(coll, True)
            rg.name = "chassis (rigid)"
        except Exception as e:
            warn.append("rigid group: " + str(e))
        for nm, _deg in S.CORNERS:
            try:
                add_wheel_joint(root, occs["wheel_" + nm], occs["motor_" + nm], "wheel_%s_joint" % nm)
                n_joints += 1
            except Exception as e:
                warn.append("joint %s: %s" % (nm, e))

        # ---- geometry check against the analysis model --------------------------------
        exp_path = os.path.join(HERE, "expected.json")
        expected = {}
        total_mass = None
        if os.path.exists(exp_path):
            with open(exp_path) as f:
                ej = json.load(f)
            expected = ej.get("parts", {})
            total_mass = ej.get("total_mass_kg")
        rows, n_pass, n_fail = [], 0, 0
        worst_v, worst_c = 0.0, 0.0
        for nm, o in occs.items():
            row = dict(part=nm)
            try:
                vol, com = physical(o)
                row.update(fusion_volume_cm3=round(vol, 4), fusion_com_cm=[round(c, 4) for c in com])
                e = expected.get(nm)
                if e:
                    dv = abs(vol - e["volume_cm3"]) / max(e["volume_cm3"], 1e-9)
                    dc = max(abs(com[i] - e["com_cm"][i]) for i in range(3))
                    if dc > COM_TOL_CM:
                        # some Fusion builds report the COM in the component's own frame
                        pspec = next(p for p in parts if p["name"] == nm)
                        w = [e["com_cm"][i] - pspec["origin"][i] * CM for i in range(3)]
                        loc = [sum(w[i] * ax[i] for i in range(3)) for ax in pspec["axes"]]
                        dc = min(dc, max(abs(com[i] - loc[i]) for i in range(3)))
                    ok = dv <= VOL_TOL and dc <= COM_TOL_CM
                    row.update(expected_volume_cm3=e["volume_cm3"], expected_com_cm=e["com_cm"],
                               volume_error_pct=round(100 * dv, 3), com_error_mm=round(10 * dc, 3), ok=ok)
                    worst_v, worst_c = max(worst_v, dv), max(worst_c, dc)
                    n_pass += int(ok)
                    n_fail += int(not ok)
            except Exception as ex:
                row["error"] = str(ex)
                n_fail += 1
            rows.append(row)

        # ---- interference ---------------------------------------------------------------------
        interf, pairs = None, []
        try:
            coll = adsk.core.ObjectCollection.create()
            for o in occs.values():
                coll.add(o)
            ii = design.createInterferenceInput(coll)
            ii.areCoincidentFacesIncluded = False
            res = design.analyzeInterference(ii)
            interf = res.count
            for i in range(res.count):
                r = res.item(i)
                pairs.append([r.entityOne.name, r.entityTwo.name])
        except Exception as e:
            warn.append("interference check: " + str(e))

        # ---- exports --------------------------------------------------------------------------
        out_dir = os.path.join(HERE, "exports")
        os.makedirs(out_dir, exist_ok=True)
        exported = []
        em = design.exportManager
        try:
            em.execute(em.createSTEPExportOptions(os.path.join(out_dir, "OmniBot.step")))
            exported.append("OmniBot.step")
        except Exception as e:
            warn.append("STEP export: " + str(e))
        try:
            em.execute(em.createFusionArchiveExportOptions(os.path.join(out_dir, "OmniBot.f3d")))
            exported.append("OmniBot.f3d")
        except Exception as e:
            warn.append("f3d export: " + str(e))
        views = [("view_top.png", (0, 0, 150), (1, 0, 0)),
                 ("view_front.png", (150, 0, 8), (0, 0, 1)),
                 ("view_side.png", (0, -150, 8), (0, 0, 1)),
                 ("view_iso.png", (70, -85, 60), (0, 0, 1))]
        for fn, eye, up in views:
            try:
                vp = set_view(app, eye, up)
                if vp.saveAsImageFile(os.path.join(out_dir, fn), 1800, 1100):
                    exported.append(fn)
            except Exception as e:
                warn.append("%s: %s" % (fn, e))

        report = dict(components=len(occs), bodies=sum(o.component.bRepBodies.count for o in occs.values()),
                      joints=n_joints, geometry_pass=n_pass, geometry_fail=n_fail,
                      worst_volume_error_pct=round(100 * worst_v, 3), worst_com_error_mm=round(10 * worst_c, 3),
                      interferences=interf, interference_pairs=pairs, exported=exported,
                      warnings=warn, parts=rows)
        with open(os.path.join(out_dir, "fusion_report.json"), "w") as f:
            json.dump(report, f, indent=2)

        # ---- save to the active cloud project ------------------------------------------------------
        saved = False
        try:
            saved = bool(app.activeDocument.saveAs("OmniBot", app.data.activeProject.rootFolder,
                                                   "Holonomic omni-wheel warehouse robot", ""))
        except Exception as e:
            warn.append("auto-save: " + str(e))

        if progress:
            progress.hide()
            progress = None

        geo_ok = n_fail == 0 and n_pass > 0
        all_ok = geo_ok and interf == 0 and n_joints == 4
        msg = ("OMNIBOT BUILT  -  %s\n\n"
               "Components: %d    Bodies: %d    Wheel joints: %d/4\n"
               "Design mass (from analysis): %s kg\n\n"
               "Geometry vs analysis: %s  (%d pass, %d fail; worst %.2f %% volume, %.2f mm COM)\n"
               "Interferences: %s\n\n"
               "Exported: %s\nFolder: %s\n\n"
               "Saved to your Fusion project: %s\n"
               "Warnings: %d%s") % (
            "ALL CHECKS PASSED" if all_ok else "SEE NOTES BELOW",
            report["components"], report["bodies"], n_joints,
            total_mass if total_mass is not None else "?",
            "PASS" if geo_ok else ("NOT CHECKED (expected.json missing)" if not expected else "FAIL"),
            n_pass, n_fail, 100 * worst_v, 10 * worst_c,
            interf if interf is not None else "not checked",
            ", ".join(exported) if exported else "nothing", out_dir,
            "yes" if saved else "no - press Ctrl+S to save",
            len(warn), ("\n - " + "\n - ".join(warn[:8])) if warn else "")
        ui.messageBox(msg, "OmniBot")
    except Exception:
        if progress:
            try:
                progress.hide()
            except Exception:
                pass
        if ui:
            ui.messageBox("OmniBot script failed:\n\n{}".format(traceback.format_exc()), "OmniBot")
