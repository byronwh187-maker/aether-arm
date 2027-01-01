"""Aether joint, size 32, revision A. Axis Z, output face at z=0, the back at z=-L. Millimetres.
Bought parts are envelopes to confirm against each maker's drawing; machined parts are real geometry."""
import math
from build123d import *

AL, ST = 2.70e-3, 7.85e-3      # g/mm3
D = 142.0                      # outside diameter
Z = dict(flange=(0, 12), gear=(12, 74), front=(74, 81), motor=(83, 125), rear=(127, 136), enc=(138, 145), drive=(148, 160), back=(127, 166))
L = 166.0

def cyl(r, a, b, ri=0.0):
    s = Pos(0, 0, -b) * Cylinder(r, b - a, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return s - Pos(0, 0, -b - 1) * Cylinder(ri, b - a + 2, align=(Align.CENTER, Align.CENTER, Align.MIN)) if ri else s
def holes(n, bcd, d, a, b, off=0.0):
    s = None
    for i in range(n):
        t = math.radians(off + 360 * i / n); h = Pos(bcd / 2 * math.cos(t), bcd / 2 * math.sin(t), 0) * cyl(d / 2, a, b); s = h if s is None else s + h
    return s
def edge(s, r, z):
    e = [x for x in s.edges().filter_by(GeomType.CIRCLE) if abs(x.center().Z - z) < .01 and x.radius > D / 2 - 1.5]
    return chamfer(e, r) if e else s

def torque_flange():
    a, b = Z['flange']; s = cyl(60, a, b, 12) - cyl(47, a + 3, b + 1, 27) - cyl(47, a - 1, a + 3.001, 27)
    for i in range(4):                                   # four measuring spokes carry all the torque
        s += Rot(0, 0, 45 + 90 * i) * Pos(37, 0, -(a + b) / 2) * Box(24, 9, b - a)
    s -= holes(8, 104, 6.6, a - 1, b + 1); s -= holes(8, 42, 5.5, a - 1, b + 1, 22.5); s -= holes(4, 74, 3.2, a - 1, a + 6)
    return s
def front_plate():
    a, b = Z['front']; s = cyl(D / 2, a, b, 16) - cyl(21, a - .01, b - 0) - holes(12, 130, 5.5, a - 1, b + 1); return s + cyl(24, a, a + 0) if False else s
def housing():
    a, b = 81, 127; s = cyl(D / 2, a, b, 57.5) - holes(12, 130, 5.0, a - 1, a + 14) - holes(8, 130, 4.2, b - 12, b + 1, 15)
    for i in range(14): s -= Pos(0, 0, -(a + 9 + i * 2.2)) * (Cylinder(D / 2 + 1, 1.0) - Cylinder(D / 2 - 1.6, 1.2))   # shallow cooling grooves
    return s
def rotor_hub():
    s = cyl(37, 83, 125, 34) + cyl(37, 83, 88, 12) + cyl(15, 66, 137, 12)   # cup: the brake nests inside the motor
    return s
def rear_plate():
    a, b = Z['rear']; s = cyl(D / 2, a, b, 21) - holes(8, 130, 5.5, a - 1, b + 1, 15) - holes(6, 100, 3.2, a - 1, b + 1); 
    for i in range(3): s -= Rot(0, 0, 120 * i + 60) * Pos(48, 0, -(a + b) / 2) * Box(8, 22, 20)      # wire slots
    return s
def rear_cover():
    s = cyl(D / 2, 136, L) - cyl(D / 2 - 4, 135, L - 4) - cyl(12.5, L - 5, L + 1); s = edge(s, 3, -L)
    s -= holes(8, 130, 5.5, 130, L - 4 - 8, 15); s -= Pos(D / 2 - 2, 0, -152) * Box(10, 26, 12)          # connector window
    return s
def cable_tube(): return cyl(11, 4, L - 1, 9) + cyl(23.5, 12.0, 14.0, 9)
def gear_unit():
    a, b = Z['gear']; s = cyl(D / 2, a + 16, b, 24) + cyl(56, a, a + 15, 24) - cyl(24.0, a - 1, a + 2.2); return s - holes(12, 130, 5.5, a + 15, b + 1)
def wave_input(): return cyl(24 - .2, 40, 72, 15)
def stator(): 
    s = cyl(57.4, 83, 125, 41.5)
    for i in range(24): s -= Rot(0, 0, 15 * i) * Pos(47, 0, -104) * Box(8.5, 2.6, 60)
    return s
def windings(): return cyl(55, 81.5, 83, 43) + cyl(55, 125, 126.5, 43)
def magnets(): return cyl(40.7, 84, 124, 37)
def brake(): return cyl(32, 100, 126.9, 16.0)
def brake_hub(): return cyl(22, 93, 99, 15)
def bearing(a): return cyl(21, a, a + 7, 15)
def enc_motor(): return cyl(27, 138, 140, 0) - cyl(15.0, 137, 141) if False else cyl(24, 137, 139, 11.8)
def enc_out(): return cyl(17, 143.5, 145.5, 11)
def enc_board(): return cyl(50, 140, 142, 14)
def drive(): 
    s = cyl(60, 149, 151, 14)
    for t, r, w, h in ((10, 40, 18, 7), (70, 42, 14, 9), (130, 40, 20, 7), (200, 42, 16, 8), (250, 40, 18, 6), (310, 42, 14, 9)): s += Rot(0, 0, t) * Pos(r, 0, -151 - h / 2 + .01) * Box(w, 14, h)
    return s
# name: (shape, colour, source, density g/mm3 or None, mass g if bought, note)
G, B, O, S = '#2FA84F', '#4C82C3', '#D98A2B', '#9AA2AB'
def parts():
    return [
     ('Torque-sensing output flange', torque_flange(), G, 'make', AL, None, 'Four spokes flex slightly; strain gauges on them measure torque'),
     ('Gear unit with crossed-roller bearing', gear_unit(), S, 'buy', None, 3100, 'Size 32, 100:1, US-made, by quote'),
     ('Gear input (wave generator)', wave_input(), O, 'buy', None, 350, 'Comes with the gear unit'),
     ('Front bearing plate', front_plate(), G, 'make', AL, None, 'Joins gear to housing and holds the front motor bearing'),
     ('Housing', housing(), G, 'make', AL, None, 'Holds the motor and carries its heat away'),
     ('Motor stator', stator(), B, 'buy', None, 760, 'US-made frameless kit, by quote'),
     ('Motor windings', windings(), '#B8672B', 'buy', None, 90, 'Part of the motor kit'),
     ('Motor magnets', magnets(), '#5B6470', 'buy', None, 230, 'Part of the motor kit'),
     ('Rotor hub', rotor_hub(), G, 'make', ST, None, 'Cup shape, so the brake sits inside the motor'),
     ('Brake', brake(), O, 'buy', None, 420, 'Spring-applied, 3 N·m class, 32 mm hole: semi-custom from a US maker'),
     ('Brake hub', brake_hub(), O, 'buy', None, 40, 'Comes with the brake'),
     ('Front motor bearing', bearing(74), S, 'buy', None, 24, '6806 ball bearing'),
     ('Rear motor bearing', bearing(128), S, 'buy', None, 24, '6806 ball bearing'),
     ('Rear plate', rear_plate(), G, 'make', AL, None, 'Holds the brake, rear bearing and encoder board'),
     ('Motor-side encoder ring', enc_motor(), B, 'buy', None, 12, 'Turns with the motor'),
     ('Output-side encoder ring', enc_out(), B, 'buy', None, 8, 'Turns with the output, through the cable tube'),
     ('Encoder board', enc_board(), B, 'buy', None, 25, 'Reads both rings'),
     ('Motor drive', drive(), B, 'buy', None, 110, '48 V, EtherCAT, certified safe-off input'),
     ('Cable tube', cable_tube(), G, 'make', AL, None, '18 mm hole; also carries the output-side encoder ring'),
     ('Rear cover', rear_cover(), G, 'make', AL, None, 'One connector, screws reached from the back')]
if __name__ == '__main__':
    P = parts(); tot = 0
    for n, s, c, src, rho, m, note in P:
        m = m if m else s.volume * rho; tot += m; print(f'{n:40s} {src:5s} {m:7.0f} g  valid={s.is_valid}')
    print('mass kg', round(tot / 1000, 2), 'length', L)
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            a, b = P[i][1], P[j][1]; ba, bb = a.bounding_box(), b.bounding_box()
            if ba.min.Z >= bb.max.Z or bb.min.Z >= ba.max.Z: continue
            x = a & b; v = sum(q.volume for q in x.solids()) if x is not None and hasattr(x, 'solids') else 0
            if v > 1: print('  OVERLAP', P[i][0], '/', P[j][0], round(v))
