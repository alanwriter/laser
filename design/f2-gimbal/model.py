"""F2 dual-axis packaging study, mm. Front is -Y. No device I/O."""
from pathlib import Path
from math import cos, sin, radians, hypot
import cadquery as cq

ROOT = Path(__file__).resolve().parent
Z = 69.0                    # tilt axis, measured from deck
GAP = 48.0                  # clear distance between cheeks
CHEEK = 7.0
PITCH = (50., 36.)          # provisional deck pattern
BASE = (64., 54.)
C = GAP/2
OUT = C+CHEEK
palette = dict(ice='DAE5EA', ink='29394A', dark='131E2A', blue='147B89',
               orange='FF963A', steel='9DADB9', brass='D59B51', black='0C1218')
# Motion groups: 0 fixed, 1 pan, 2 pan + tilt. Last vector is for exploded view.
parts = []


def part(name, wp, mat, group, shift=(0,0,0)):
    obj = wp.val()
    assert obj.isValid() and obj.Volume() > 0, name
    parts.append((name, obj, mat, group, shift))


def ring(start, end, outer, bore, axis='z', bevel=.18):
    pl, origin = {'z':('XY',(0,0,start)), 'x':('YZ',(start,0,Z)),
                  'front':('XZ',(0,-start,Z))}[axis]
    q = cq.Workplane(pl,origin=origin).circle(outer)
    if bore:
        q = q.circle(bore)
    q = q.extrude(end-start)
    return q.edges('%CIRCLE').chamfer(bevel) if bevel else q


def shell(width, depth, height, center_z, corner):
    return cq.Workplane('XY').box(width,depth,height).edges('|Z').fillet(corner).translate((0,0,center_z))


# Stationary foot with a continuous vertical passage.
foot = shell(*BASE,4,2,8).edges('not |Z').fillet(.7)
holes = [(i*PITCH[0]/2,j*PITCH[1]/2) for i in (-1,1) for j in (-1,1)]
foot = foot.faces('>Z').workplane().pushPoints(holes).slot2D(10,3.6,90).cutThruAll()
foot = foot.cut(ring(-1,5,7,0,bevel=0))
part('01_Deck',foot,'ink',0,(0,0,-22))
part('02_PanSeat',ring(4,7,23,7,bevel=.5),'dark',0,(0,0,-10))
part('03_PanServo',ring(7,23,21.5,7,bevel=.85),'blue',0,(0,0,-10))
part('04_IndexBand',ring(23,24.5,21,7),'orange',0,(0,0,-10))
part('05_PanBearing',ring(24.5,26,20,7),'dark',0,(0,0,-10))
part('06_PanOutput',ring(26.5,29,20.5,7,bevel=.35),'steel',1)
part('07_PanHub',ring(26,26.5,13,7,bevel=0),'steel',1)
part('08_PanSlipRing',ring(2,27,6,0),'brass',0,(0,0,-42))

# One-piece yoke with radiused crowns and slotted lower webs.
fork = cq.Workplane('XY').box(OUT*2,32,6).translate((0,0,32))
for x in (-OUT,C):
    cheek = (cq.Workplane('YZ',origin=(x,0,0)).moveTo(-16,32)
             .lineTo(-16,Z).threePointArc((0,Z+16),(16,Z)).lineTo(16,32).close().extrude(CHEEK))
    fork = fork.union(cheek)
fork = fork.edges('|Y and <Z').fillet(4)
fork = fork.edges('|Y').filter(lambda e: abs(e.Center().z-35)<.01).fillet(3)
fork = fork.edges('|Z').fillet(1.15)
fork = fork.cut(ring(28,36,7,0,bevel=0))
fork = fork.cut(ring(-OUT-1,OUT+1,9,0,'x',0))
window = cq.Workplane('YZ',origin=(-OUT-1,0,43)).slot2D(19,7).extrude(2*OUT+2)
fork = fork.cut(window)
fork = fork.edges().filter(lambda e: abs(e.Center().z-43)<4 and
                            abs(e.Center().x)>C-.01 and abs(e.Center().y)<10).fillet(.55)
part('09_Yoke',fork,'ice',1)

# Tilt drive at +X, hollow support and electrical rotary interface at -X.
for side in (-1,1):
    def radial(name,a,b,od,id_,mat,group=1,offset=0,edge=.18):
        lo,hi = (a,b) if side==1 else (-b,-a)
        part(name,ring(lo,hi,od,id_,'x',edge),mat,group,(side*offset,0,0))
    key = 'R' if side==1 else 'L'
    radial(key+'_Bearing',C,OUT,9,6,'steel',1,12)
    radial(key+'_Trunnion',19,OUT,5.9,4.5 if side==-1 else 0,'ink',2,7)
    radial(key+'_Shoulder',19,21.5,10,6,'blue',2,7)
    radial(key+'_BearingFlange',21.5+0.6,C,11,6,'ink',1,12)
    radial(key+'_Seat',OUT,OUT+2,14,6,'dark',1,17)
    if side==1:
        radial('R_TiltServo',OUT+2,OUT+15,14.5,0,'blue',1,20,.7)
        radial('R_Bezel',OUT+15,OUT+16.5,14,0,'orange',1,20)
        radial('R_Cover',OUT+16.5,OUT+18,13.5,0,'dark',1,20,.4)
        radial('R_Insert',OUT+18,OUT+18.8,9,0,'ink',1,20)
    else:
        radial('L_TiltSlipRing',19,OUT+9,4,0,'brass',1,36)
        radial('L_Collar',OUT+2,OUT+9,12,5,'blue',1,23,.6)
        radial('L_Cover',OUT+9,OUT+11,11,0,'dark',1,29)
    end = OUT+(18 if side==1 else 11)
    for i in range(4):
        a = radians(45+90*i)
        r = 11.25 if side==1 else 8
        screw = ring(end,end+.55,1.28,0,'x',.12)
        screw = screw.cut(cq.Workplane('YZ',origin=(end+.2,0,Z)).polygon(6,1.35).extrude(1))
        if side==-1:
            screw = screw.mirror('YZ')
        part(key+'_Bolt'+str(i), screw.translate((0,r*cos(a),r*sin(a))),
             'steel',1,(side*(24 if side==1 else 32),0,0))

# Hollow instrument enclosure, removable front plate and generic aperture.
def capsule(start, end, w, h, fillet):
    return (cq.Workplane('XZ',origin=(0,-start,Z)).rect(w,h).extrude(end-start)
            .edges('|Y').fillet(fillet))


pod = capsule(-19,14,38,28,8).faces('>Y').edges().fillet(3)
pod = pod.cut(capsule(-16,15,32,22,5))
pod = pod.cut(ring(-20,-15,4.5,0,'x',0))
part('10_Pod',pod,'ink',2,(0,0,40))
for name,a,b,color,move in [('11_Gasket',14,15,'orange',6),('12_Face',15,18,'ice',12)]:
    panel = capsule(a,b,38,28,8).cut(ring(a-1,b+1,7,0,'front',0))
    if name.startswith('12'):
        panel = panel.faces('<Y').edges().fillet(.65)
    part(name,panel,color,2,(0,-move,40))
part('13_Port',ring(18,21,10,5,'front',.4),'dark',2,(0,-19,40))
part('14_Rim',ring(21,22,9.25,5,'front'),'orange',2,(0,-19,40))
part('15_Trim',ring(22,23.5,8.6,5,'front',.35),'ink',2,(0,-19,40))
part('16_Dummy',ring(19,23,4.98,0,'front'),'black',2,(0,-19,40))
for i in (-1,1):
    for j in (-1,1):
        cap = ring(18,18.6,1.35,0,'front',.12).cut(
            cq.Workplane('XZ',origin=(0,-18.26,Z)).polygon(6,1.55).extrude(1))
        part(f'Face_{i+2}_{j+2}',cap.translate((13*i,0,7.8*j)),'steel',2,(0,-15,40))


def check():
    # Every pair must have zero overlap volume at neutral, including shaft fits.
    for i, (name, solid, *_) in enumerate(parts):
        a = solid.BoundingBox()
        for other, body, *_ in parts[:i]:
            b = body.BoundingBox()
            if all(min(getattr(a,k+'max'),getattr(b,k+'max')) >
                   max(getattr(a,k+'min'),getattr(b,k+'min'))+1e-5 for k in 'xyz'):
                assert solid.intersect(body).Volume() < 1e-5, (name,other)
    # The full tilt body fits this cylinder, except the coaxial trunnions.
    # Include the rim and face fasteners. All tilt positions fit this radial bound.
    sweep = max(hypot(19,14), hypot(21,10), hypot(22,9.25), hypot(23.5,8.6))
    assert Z-35 > sweep and C > 19
    # A cylinder and a box enclose all orientations around X. Check actual
    # B-reps against those bounds, including any later enclosure edits.
    envelope = ring(-19,19,sweep,0,'x',0).val()
    for name, solid, _, group, _ in parts:
        if group == 2 and name.startswith(('L_', 'R_')):
            continue  # coaxial solids of revolution unchanged at any angle
        if group == 2:
            assert solid.cut(envelope).Volume() < 1e-5, name
        else:
            assert solid.intersect(envelope).Volume() < 1e-5, name
        if group == 1:
            assert solid.cut(ring(25,90,53,0,bevel=0).val()).Volume() < 1e-5, name
    assert hypot(19,sweep) < 53
    print('Solids',len(parts),'tilt radius <=',round(sweep,3),'web clearance >=',round(Z-35-sweep,3))


if __name__ == '__main__':
    check()
    asm = cq.Assembly(name='F2_Orbit')
    for name, body, mat, group, shift in parts:
        asm.add(body,name=name,color=cq.Color('#'+palette[mat]))
    asm.export(str(ROOT/'F2-Orbit.step'))
