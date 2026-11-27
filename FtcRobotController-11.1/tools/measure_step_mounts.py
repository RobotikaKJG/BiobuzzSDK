#!/usr/bin/env python3
"""Independently reproduce mounting measurements from the Simplic1ty STEP export.

Requires Python 3 and numpy; no CAD kernel or Onshape credentials are required.
This checks the exact exported assembly's product/occurrence IDs, not arbitrary
STEP models. Measurements use CAD -Y as robot forward and +X as robot left.
Usage: python3 tools/measure_step_mounts.py /path/to/Simplic1ty.step --output /tmp/result.json
"""
from pathlib import Path
import re, mmap, json, hashlib
import numpy as np

EXPECTED_SHA256 = "657faa8f6980650f0c516ade775e88f5c27f4d9ec04d0897a9ddc36da6022f61"
ASSEMBLY_URL = "https://cad.onshape.com/documents/628efb6cccddaf33263c38f5/w/38c90fe1c623bf93d820df88/e/2ed8916bdee5c99f2bc79430"

class Step:

    def __init__(self, path):
        self.f = open(path, 'rb')
        self.m = mmap.mmap(self.f.fileno(), 0, access=mmap.ACCESS_READ)
        self.offsets = {int(x.group(1)): x.start() for x in re.finditer(b'(?m)^#(\\d+)=', self.m)}
        self.cache = {}

    def get(self, i):
        a = self.offsets[i]
        b = self.m.find(b';', a)
        s = self.m[a:b + 1].decode('latin1')
        return s

    def refs(self, i):
        return [int(x) for x in re.findall('#(\\d+)', self.get(i).split('=', 1)[1])]

    def args(self, i):
        s = self.get(i).split('=', 1)[1]
        a = s.find('(')
        return s[a + 1:s.rfind(')')]

    def nums(self, i):
        s = self.args(i)
        tail = s[s.find('(') + 1:s.rfind(')')]
        return np.array([float(x) for x in tail.split(',')])

    def axis(self, i):
        s = self.get(i)
        args = self.args(i)
        refs = self.refs(i)
        if 'AXIS2_PLACEMENT_3D' not in s:
            raise ValueError(s)
        origin = self.nums(refs[0])
        parts = args.split(',')
        z = self.nums(int(parts[2][1:])) if parts[2].startswith('#') else np.array([0.0, 0.0, 1.0])
        x = self.nums(int(parts[3][1:])) if parts[3].startswith('#') else np.array([1.0, 0.0, 0.0])
        z = z / np.linalg.norm(z)
        x = x - z * np.dot(x, z)
        x = x / np.linalg.norm(x)
        y = np.cross(z, x)
        T = np.eye(4)
        T[:3, :3] = np.column_stack([x, y, z])
        T[:3, 3] = origin
        return T

    def geometry(self, pd):
        rep = self.pd_rep[pd]
        rep = self.brep_reps.get(rep, rep)
        todo = list(self.refs(rep))
        visited = set()
        out = []
        while todo:
            i = todo.pop()
            if i in visited:
                continue
            visited.add(i)
            s = self.get(i)
            if any(('=' + t + '(' in s for t in ('CIRCLE', 'CYLINDRICAL_SURFACE', 'TOROIDAL_SURFACE'))):
                out.append((i, s))
            if any(('=' + t + '(' in s for t in ('AXIS2_PLACEMENT_3D', 'CARTESIAN_POINT', 'DIRECTION', 'GEOMETRIC_REPRESENTATION_CONTEXT'))):
                continue
            if i != rep and ('REPRESENTATION(' in s or '=REPRESENTATION_CONTEXT' in s):
                continue
            todo.extend(self.refs(i))
        return out

    def build(self):
        self.brep_reps = {}
        for mt in re.finditer(b'(?m)^#(\\d+)=SHAPE_REPRESENTATION_RELATIONSHIP\\(', self.m):
            rr = self.refs(int(mt.group(1)))
            self.brep_reps[rr[0]] = rr[1]
        self.representation_mismatches = []
        self.nauos = {}
        pds = {}
        self.pd_rep = {}
        sd = []
        cdr = []
        trans = {}
        rel = {}
        forms = {}
        products = {}
        pds_formation = {}
        match = re.compile(b'(?m)^#(\\d+)=(NEXT_ASSEMBLY_USAGE_OCCURRENCE|PRODUCT_DEFINITION_SHAPE|SHAPE_DEFINITION_REPRESENTATION|CONTEXT_DEPENDENT_SHAPE_REPRESENTATION|ITEM_DEFINED_TRANSFORMATION|PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE|PRODUCT_DEFINITION_FORMATION|PRODUCT_DEFINITION|PRODUCT|\\()(?=[(\\s])')
        for mt in match.finditer(self.m):
            i = int(mt.group(1))
            typ = mt.group(2).decode()
            s = self.get(i)
            refs = self.refs(i)
            if typ == 'NEXT_ASSEMBLY_USAGE_OCCURRENCE':
                strings = re.findall("'((?:[^']|'')*)'", s)
                self.nauos[i] = {'nauo': i, 'name': strings[1].replace('\n', ''), 'parent': refs[0], 'child': refs[1]}
            elif typ == 'PRODUCT_DEFINITION_SHAPE':
                pds[i] = refs[0]
            elif typ == 'SHAPE_DEFINITION_REPRESENTATION':
                sd.append(refs[:2])
            elif typ == 'CONTEXT_DEPENDENT_SHAPE_REPRESENTATION':
                cdr.append(refs[:2])
            elif typ == 'ITEM_DEFINED_TRANSFORMATION':
                trans[i] = refs[:2]
            elif typ == '(' and 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in s:
                rr = re.search('REPRESENTATION_RELATIONSHIP\\(.*?#(\\d+),#(\\d+)\\)', s, re.S)
                tr = re.search('REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION\\(#(\\d+)\\)', s)
                rel[i] = (int(rr[1]), int(rr[2]), int(tr[1]))
            elif typ.startswith('PRODUCT_DEFINITION_FORMATION'):
                forms[i] = refs[0]
            elif typ == 'PRODUCT_DEFINITION':
                pds_formation[i] = refs[0]
            elif typ == 'PRODUCT':
                strings = re.findall("'((?:[^']|'')*)'", s)
                products[i] = strings[1].replace('\n', '')
        for ps, r in sd:
            if ps in pds:
                self.pd_rep[pds[ps]] = r
        self.pd_names = {pd: products.get(forms.get(frm, ''), '?') for pd, frm in pds_formation.items()}
        for rr, ps in cdr:
            n = pds[ps]
            if n not in self.nauos:
                continue
            nobj = self.nauos[n]
            rep1, rep2, tr = rel[rr]
            a, b = trans[tr]
            A = self.axis(a)
            B = self.axis(b)
            T = B @ np.linalg.inv(A)
            nobj['rel'] = [rep1, rep2, tr]
            nobj['matrix'] = T
            if self.pd_rep.get(nobj['child']) != rep1 or self.pd_rep.get(nobj['parent']) != rep2:
                self.representation_mismatches.append(n)
        children = {}
        for n in self.nauos.values():
            children.setdefault(n['parent'], []).append(n)
        self.occurrences = []

        def rec(pd, T, path):
            for n in children.get(pd, []):
                W = T @ n['matrix']
                p = path + [n['nauo']]
                self.occurrences.append(dict(n, world=W, path=p))
                rec(n['child'], W, p)
        rec(2175264, np.eye(4), [])
        return self

def measure(path):
    digest = hashlib.sha256()
    with open(path, "rb") as source_file:
        for chunk in iter(lambda: source_file.read(1024 * 1024), b""):
            digest.update(chunk)
    source_sha256 = digest.hexdigest()
    if source_sha256 != EXPECTED_SHA256:
        raise ValueError("This extractor requires the recorded Simplic1ty STEP export; "
                         "a different export needs renewed feature and unit checks")
    step = Step(path).build()
    if step.representation_mismatches:
        raise ValueError(f"Unexpected representation transforms: {step.representation_mismatches}")
    by_path = {tuple(o["path"]): o for o in step.occurrences}
    pivot = by_path[(16370, 16366)]
    wheels = [by_path[p] for p in [(16493, 16492, 16461), (16655, 16654, 16540)]]
    mounts = [by_path[p] for p in [(15904,), (16097,)]]
    forward_pod = by_path[(16330, 16298)]
    strafe_pod = by_path[(16532, 16526)]
    # Verify the analytic feature IDs as well as occurrence placement matrices.
    gear_axis = step.axis(step.refs(183186)[0])
    wheel_axis = step.axis(step.refs(862421)[0])
    pod_axis = step.axis(step.refs(858448)[0])
    if not (np.allclose(gear_axis[:2, 3], 0, atol=1e-10)
            and np.allclose(abs(gear_axis[:3, 2]), [0, 0, 1], atol=1e-10)
            and np.allclose(wheel_axis[:3, 3], 0, atol=1e-10)
            and np.allclose(abs(wheel_axis[:3, 2]), [0, 1, 0], atol=1e-10)
            and np.allclose(abs(pod_axis[:3, 2]), [0, 1, 0], atol=1e-10)):
        raise ValueError("Unexpected analytic feature centers or axes")
    # Opposite-side wheel solids are absent; symmetric wheel-clearance mount bodies
    # establish the chassis X midplane independently of wheel presence.
    mount_origins = [o["world"][:3, 3] * 1000 for o in mounts]
    midplane_x = (mount_origins[0][0] + mount_origins[1][0]) / 2 + 130.0
    wheel_center = np.mean([o["world"][:3, 3] * 1000 for o in wheels], axis=0)
    wheel_center[0] = midplane_x
    pivot_mm = pivot["world"][:3, 3] * 1000
    delta = pivot_mm - wheel_center
    pod_a = forward_pod["world"] @ pod_axis
    pod_b = strafe_pod["world"] @ pod_axis
    if not (abs(pod_a[0, 2]) > 0.999999 and abs(pod_b[1, 2]) > 0.999999):
        raise ValueError("Unexpected odometry pod axle orientations")
    # Current Pedro/Pinpoint settings: forwardPodY=123.6 mm left;
    # strafePodX=0 mm forward. Axis coordinates remain fixed as pod arms move.
    origin_xy = np.array([pod_a[0, 3] * 1000 - 123.6, pod_b[1, 3] * 1000])
    pivot_relative_origin = [float(origin_xy[1] - pivot_mm[1]), float(pivot_mm[0] - origin_xy[0])]
    return {
        "source": {
            "assembly_url": ASSEMBLY_URL,
            "filename": Path(path).name,
            "byte_count": Path(path).stat().st_size,
            "sha256": source_sha256,
            "root_product_definition": 2175264,
            "length_unit": "metre",
            "length_unit_entity": 2174040,
            "model_tolerance_mm": 0.02,
            "tolerance_entity": 2173962,
            "export_timestamp_utc": "2026-11-16T16:14:29Z"
        },
        "method": "Independent raw STEP assembly transforms and analytic circle/cylinder axes; no CAD kernel.",
        "assembly_occurrences": len(step.occurrences),
        "representation_transform_mismatches": len(step.representation_mismatches),
        "coordinate_convention": {"robot_forward": "CAD -Y (intake)", "robot_left": "CAD +X", "robot_up": "CAD +Z"},
        "turret_axis": {
            "part_name": pivot["name"], "occurrence_path": pivot["path"],
            "product_definition": pivot["child"], "point_mm": pivot_mm.tolist(),
            "unit_direction": pivot["world"][:3, 2].tolist(),
            "analytic_evidence": {"circle_entity": 183186, "axis_placement_entity": 1045873, "radius_mm": 66.0, "local_center_xy_mm": [0, 0]}
        },
        "modeled_drive_wheel_centers": [{
            "part_name": o["name"], "occurrence_path": o["path"], "product_definition": o["child"],
            "center_mm": (o["world"][:3, 3] * 1000).tolist(), "unit_axis": o["world"][:3, 1].tolist()
        } for o in wheels],
        "drive_wheel_analytic_evidence": {"cylindrical_surface_entity": 862421, "radius_mm": 24.5, "local_axis": "Y through origin; symmetric end circles at Y=-6 and +6 mm"},
        "chassis_symmetry_evidence": {
            "part_name": "Part 9", "product_definition": 2175327,
            "occurrence_paths": [o["path"] for o in mounts],
            "world_origins_mm": [p.tolist() for p in mount_origins],
            "local_symmetry_center_x_mm": 130.0, "wheel_clearance_radius_mm": 55.0,
            "circle_entities": [161362, 161363, 161365], "cad_x_midplane_mm": float(midplane_x)
        },
        "wheel_chassis_reference_center_mm": wheel_center.tolist(),
        "pivot_from_wheel_chassis_center_forward_left_mm": [float(-delta[1]), float(delta[0])],
        "odometry_pods": {
            "forward_pod": {"occurrence_path": forward_pod["path"], "axle_constant_cad_x_mm": float(pod_a[0, 3] * 1000)},
            "strafe_pod": {"occurrence_path": strafe_pod["path"], "axle_constant_cad_y_mm": float(pod_b[1, 3] * 1000)},
            "analytic_circle_entity": 858448,
            "configured_forward_pod_left_mm": 123.6,
            "configured_strafe_pod_forward_mm": 0.0,
            "configured_localizer_origin_cad_xy_mm": origin_xy.tolist()
        },
        "pivot_from_configured_localizer_origin_forward_left_mm": pivot_relative_origin,
        "recommended_rounded_camera_pivot_forward_left_cm": [round(x / 10, 4) for x in pivot_relative_origin],
        "limits": [
            "Only two named mecanum wheel cores are present, both on CAD -X side. Chassis lateral midplane uses symmetric mount geometry, not four actual wheel centers.",
            "Model tolerance is 0.02 mm. Exported numerical precision does not establish physical build accuracy.",
            "Localizer result assumes current forwardPodY=123.6 mm and strafePodX=0 mm; changes to those offsets require recomputation.",
            "Loose spare outtake assembly rooted at occurrence [16241] and the obsolete CAD camera mounting are excluded."
        ]
    }


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step_path", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.output and (args.output.resolve() == args.step_path.resolve()
                        or (args.output.exists() and args.output.samefile(args.step_path))):
        parser.error("Output must not overwrite the input STEP file")
    result = measure(args.step_path)
    rendered = json.dumps(result, indent=2) + "\n"
    if args.output:
        args.output.write_text(rendered)
    print(rendered, end="")
