"""Pack the exact CAD tessellation in an offline, dependency-free WebGL viewer."""
import base64
import json
import struct
from model import ROOT, Z, parts, palette


def encode(rows, fmt):
    return base64.b64encode(b''.join(struct.pack(fmt, *row) for row in rows)).decode()


if __name__ == '__main__':
    meshes = []
    for name, body, mat, group, shift in parts:
        v, f = body.tessellate(.05, .115)
        xyz = encode(([round(u*100) for u in p.toTuple()] for p in v), '<3h')
        meshes.append([palette[mat], group, shift, xyz, encode(f,'<3H')])
    template = (ROOT/'viewer.template.html').read_text()
    (ROOT/'F2-Orbit.html').write_text(template.replace('/*AXIS*/69',str(Z))
                                      .replace('/*MESHES*/[]',json.dumps(meshes,separators=(',',':'))))
