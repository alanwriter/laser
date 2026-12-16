"""Export Orbit reference, separated shells, and a small SG90 body fit gauge."""
from pathlib import Path

import cadquery as cq
import lib3mf as mf
import numpy as np

from model import ROOT, palette, parts

wrapper = mf.get_wrapper()


def mesh_data(solid, bed_origin):
    points, faces = solid.tessellate(.025, .115)
    # OpenCascade duplicates boundary vertices of adjacent faces. Weld before
    # writing so the slicer receives one oriented, closed mesh per solid.
    xyz, inverse = np.unique(np.round([p.toTuple() for p in points], 5),
                             axis=0, return_inverse=True)
    if bed_origin is not None:
        xyz += np.array([*bed_origin, 0.0]) - xyz.min(axis=0)
    triangles = inverse.reshape(-1)[faces]
    a, b, c = xyz[triangles].transpose(1, 0, 2)
    volume = (a * np.cross(b, c)).sum() / 6
    assert abs(volume/solid.Volume()-1) < .005, (volume, solid.Volume())
    return ([mf.Position(tuple(p)) for p in xyz],
            [mf.Triangle(tuple(t)) for t in triangles])


def export(path: Path, objects, layout=None):
    assembly = layout is None
    model = wrapper.CreateModel()
    model.SetUnit(mf.ModelUnit.MilliMeter)
    transform = wrapper.GetIdentityTransform()
    materials = model.AddBaseMaterialGroup() if assembly else None
    colors = {}
    meshes = []
    for name, solid, mat in objects:
        obj = model.AddMeshObject()
        obj.SetName(name)
        origin = None
        if layout:
            x, y, tip = layout[name]
            if tip:
                solid = solid.rotate((0,0,0), (1,0,0), -90)
            origin = (x,y)
        obj.SetGeometry(*mesh_data(solid, origin))
        if assembly:
            if mat not in colors:
                rgb = bytes.fromhex(palette[mat])
                colors[mat] = materials.AddMaterial(mat, mf.Color(*rgb, 255))
            obj.SetObjectLevelProperty(materials.GetResourceID(), colors[mat])
            meshes.append(obj)
        else:
            model.AddBuildItem(obj, transform)
    if assembly:
        group = model.AddComponentsObject()
        group.SetName('F2 Orbit - reference only')
        for mesh in meshes:
            group.AddComponent(mesh, transform)
        model.AddBuildItem(group, transform)
    model.QueryWriter('3mf').WriteToFile(str(path))

    check = wrapper.CreateModel()
    reader = check.QueryReader('3mf')
    reader.SetStrictModeActive(True)
    reader.ReadFromFile(str(path))
    assert not reader.GetWarningCount() and check.GetUnit() == mf.ModelUnit.MilliMeter
    build = check.GetBuildItems()
    assert sum(1 for _ in iter(build.MoveNext, False)) == (1 if assembly else len(objects))
    it = check.GetMeshObjects()
    count = 0
    while it.MoveNext():
        obj = it.GetCurrentMeshObject()
        assert obj.IsValid() and obj.IsManifoldAndOriented(), obj.GetName()
        count += 1
    assert count == len(objects)
    print(path.name, count, 'closed meshes')


if __name__ == '__main__':
    export(ROOT/'F2-Orbit.3mf', [(n,s,m) for n,s,m,*_ in parts])
    layout = {'01_Deck': (0,0,False), '09_Yoke': (0,62,False),
              '10_Pod': (73,0,True), '12_Face': (73,37,True)}
    export(ROOT/'F2-Orbit-shells.3mf',
           [(n,s,m) for n,s,m,*_ in parts if n in layout], layout)
    gauge = (cq.Workplane('XY').rect(40,21).extrude(2).edges('|Z').fillet(2)
             .faces('>Z').workplane().rect(23.8,13.2).cutThruAll())
    name = 'SG90 body 23.8 x 13.2'
    export(ROOT/'SG90-fit.3mf', [(name,gauge.val(),None)], {name:(0,0,False)})
