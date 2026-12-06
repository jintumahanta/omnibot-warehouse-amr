"""Offline check of omni_robot.urdf.xacro without ROS.

A minimal xacro expander for exactly the constructs this file uses (arg, property, macro,
macro call, if, ${...} expressions, $(arg) / $(find)), then structural checks on the URDF.
"""
import math, os, re, sys, copy
import numpy as np
from lxml import etree

PKG = sys.argv[1]
XNS = "http://www.ros.org/wiki/xacro"
X = "{%s}" % XNS


def expand(path, args):
    tree = etree.parse(path)
    root = tree.getroot()
    props = {"pi": math.pi, "cos": math.cos, "sin": math.sin}
    macros = {}

    def subst(text, scope):
        if text is None:
            return None
        text = re.sub(r"\$\(arg (\w+)\)", lambda m: args[m.group(1)], text)
        text = re.sub(r"\$\(find (\w+)\)", lambda m: PKG, text)

        def ev(m):
            v = eval(m.group(1), {"__builtins__": {}}, {**props, **scope})
            return str(v)
        if re.fullmatch(r"\$\{[^}]*\}", text.strip()):
            v = eval(text.strip()[2:-1], {"__builtins__": {}}, {**props, **scope})
            return v
        return re.sub(r"\$\{([^}]*)\}", ev, text)

    def process(el, scope, out_parent):
        for child in list(el):
            if not isinstance(child.tag, str):
                continue
            tag = child.tag
            if tag == X + "arg":
                args.setdefault(child.get("name"), child.get("default"))
            elif tag == X + "property":
                v = subst(child.get("value"), scope)
                try:
                    v = float(v) if not isinstance(v, (bool, float, int)) else v
                except (TypeError, ValueError):
                    pass
                props[child.get("name")] = v
            elif tag == X + "macro":
                macros[child.get("name")] = (child.get("params").split(), child)
            elif tag == X + "if":
                if subst(child.get("value"), scope) in (True, "true", "1", 1):
                    process(child, scope, out_parent)
            elif tag.startswith(X):
                name = tag[len(X):]
                params, body = macros[name]
                sc = dict(scope)
                for pn in params:
                    v = subst(child.get(pn), scope)
                    try:
                        v = float(v)
                    except (TypeError, ValueError):
                        pass
                    sc[pn] = v
                process(body, sc, out_parent)
            else:
                new = etree.SubElement(out_parent, tag, nsmap=None)
                for k, v in child.attrib.items():
                    new.set(k, str(subst(v, scope)))
                if child.text and child.text.strip():
                    new.text = str(subst(child.text, scope))
                process(child, scope, new)

    out = etree.Element("robot", name=root.get("name"))
    process(root, {}, out)
    return out


def check(mode):
    urdf = expand(os.path.join(PKG, "urdf", "omni_robot.urdf.xacro"), {"drive_mode": mode})
    links = {l.get("name"): l for l in urdf.findall("link")}
    joints = urdf.findall("joint")
    errs = []
    # tree: every child has one parent, single root = base_link
    children = [j.find("child").get("link") for j in joints]
    parents = [j.find("parent").get("link") for j in joints]
    roots = set(links) - set(children)
    if roots != {"base_link"}:
        errs.append("roots %s" % roots)
    for p in parents + children:
        if p not in links:
            errs.append("missing link " + p)
    # meshes exist
    for m in urdf.iter("mesh"):
        fn = m.get("filename").replace("file://", "")
        if not os.path.exists(fn):
            errs.append("missing mesh " + fn)
    # inertias: positive definite + triangle inequality
    total = 0.0
    for name, l in links.items():
        i = l.find("inertial")
        if i is None:
            continue
        m = float(i.find("mass").get("value"))
        total += m
        a = {k: float(v) for k, v in i.find("inertia").attrib.items()}
        I = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]])
        ev = np.linalg.eigvalsh(I)
        if ev.min() <= 0 or ev.max() > ev.sum() - ev.max() + 1e-12:
            errs.append("bad inertia " + name + str(ev))
    # wheel joints: axis = +-y, positions
    wj = {j.get("name"): j for j in joints if j.get("name").startswith("wheel_")}
    plugins = [p.get("name") for p in urdf.iter("plugin")]
    jc = [p for p in urdf.iter("plugin") if p.get("name").endswith("JointController")]
    fc = [p.findtext("use_force_commands") for p in jc]
    fric, contact = {}, {}
    for g in urdf.findall("gazebo"):
        ref = g.get("reference", "")
        if ref.startswith("wheel_"):
            fd = g.findtext("fdir1")
            fric[ref] = (g.findtext("mu1"), g.findtext("mu2"), None)
            contact[ref] = (None, [float(v) for v in fd.split()] if fd else None)
    # every wheel needs a URDF collision whose name (if any) contains the link name, otherwise the
    # URDF->SDF converter will not attach the friction tags to it (this broke v2.0 and v2.1)
    for name, l in links.items():
        if name.startswith("wheel_"):
            cols = l.findall("collision")
            if not cols:
                errs.append("%s has no collision: it cannot touch the floor" % name)
            for c in cols:
                if c.get("name") and name not in c.get("name"):
                    errs.append("%s collision name '%s' lacks the link name: friction would be dropped"
                                % (name, c.get("name")))
    # grip direction must be perpendicular to the wheel axle (= its rolling direction)
    for n, j in wj.items():
        link = j.find("child").get("link")
        yaw = float(j.find("origin").get("rpy").split()[2])
        axle = np.array([-math.sin(yaw), math.cos(yaw), 0.0])     # wheel y axis in base_link
        roll = np.cross(axle, [0, 0, 1])
        fd = contact[link][1]
        if mode == "wheels":
            # fdir1 is in the collision (= wheel link) frame: it must be the joint axis
            ax = [abs(float(v)) for v in j.find("axis").get("xyz").split()]
            if fd is None or [abs(v) for v in fd] != ax:
                errs.append("%s: fdir1 %s is not the wheel axle %s" % (link, fd, ax))
        if wj and link not in links:
            errs.append("missing wheel link " + link)
    print("mode=%s links=%d joints=%d meshes=%d mass=%.3f kg" % (mode, len(links), len(joints),
          len(list(urdf.iter("mesh"))), total))
    for n, j in sorted(wj.items()):
        o = j.find("origin")
        print("   %-16s xyz=%s rpy=%s axis=%s" % (n, o.get("xyz"), o.get("rpy"), j.find("axis").get("xyz")))
    print("   plugins:", sorted(set(plugins)), "| JointControllers:", len(jc), "force:", fc)
    print("   wheel contact (mu along fdir1, mu2, expressed_in):", sorted(set(map(str, fric.values()))))
    print("   fdir1 per wheel:", {k: [round(x, 3) for x in v[1]] if v[1] else None for k, v in sorted(contact.items())})
    if mode == "wheels":
        if len(jc) != 4 or fc != ["true"] * 4 or any(f != ("0.03", "0.9", None) for f in fric.values()):
            errs.append("wheels-mode plugin/friction setup wrong")
        if any("VelocityControl" in p for p in plugins):
            errs.append("VelocityControl must be absent in wheels mode")
        cmax = [float(p.findtext("cmd_max")) for p in jc]
        print("   torque limit", cmax[0], "N m, kp", jc[0].findtext("p_gain"), "ki", jc[0].findtext("i_gain"))
    else:
        if not any("VelocityControl" in p for p in plugins) or len(jc) != 4:
            errs.append("velocity-mode plugins wrong")
    out = os.path.join("/tmp", "omni_robot_%s.urdf" % mode)
    etree.ElementTree(urdf).write(out, pretty_print=True)
    print("   errors:", errs or "none", "->", out)
    return not errs


ok = all(check(m) for m in ("wheels", "velocity"))
sys.exit(0 if ok else 1)
