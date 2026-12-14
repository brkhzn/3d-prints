"""Gridfinity 3x2 cradle for Anker Nano Charging Station 7-in-1 100W (A91C8).
pip install manifold3d trimesh numpy lxml networkx scipy ;  python anker_cradle.py
Axes: x = charger width, y = depth (front/screen at -y), z = up. All mm."""
import os, sys
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection

# ---- charger (Anker spec) ----
W, D, H = 121.0, 72.6, 53.2
# ---- fit: raise if too tight, lower if loose ----
CLEAR = 0.4            # gap per side
# ---- cradle ----
NX, NY = 3, 2
FLOOR = 7.0            # 1 Gridfinity height unit
LIP = 4.0              # front/rear lip above floor
RIM = 2.0              # side rim, below the retractable cable recess
POST = 16.0            # rear side posts
POST_LEN = 17.0        # recess ends ~20 mm from the rear
RET, RET_H = 5.0, 10.0 # rear corner return, stays clear of the power cord
R_IN = 8.0             # must be below the charger's ~10.5 mm bottom edge radius

def rr(w, d, r, n=64):
    return CrossSection([[[x*(w/2-r)+r*np.cos(a), y*(d/2-r)+r*np.sin(a)]
            for x, y, s in ((1,1,0),(-1,1,1),(-1,-1,2),(1,-1,3))
            for a in np.linspace(s*np.pi/2, (s+1)*np.pi/2, n//4+1)]])

def slab(w, d, r, z0, z1): return rr(w, d, r).extrude(z1-z0).translate([0, 0, z0])
def hull(*m): return Manifold.batch_hull(list(m))
def box(x0, x1, y0, y1, z0, z1): return Manifold.cube([x1-x0, y1-y0, z1-z0]).translate([x0, y0, z0])
def thin(w, d, r, z): return slab(w, d, r, z, z+1e-3)

def foot():
    a = hull(thin(35.6, 35.6, .8, 0), thin(37.2, 37.2, 1.6, .8))
    b = hull(thin(37.2, 37.2, 1.6, .8), thin(37.2, 37.2, 1.6, 2.6))
    c = hull(thin(37.2, 37.2, 1.6, 2.6), thin(41.5, 41.5, 3.75, 4.75))
    return a + b + c

def build():
    ox, oy = NX*42-.5, NY*42-.5
    pw, pd = W+2*CLEAR, D+2*CLEAR
    X, Y = ox/2, oy/2
    m = slab(ox, oy, 3.75, 4.75, FLOOR)
    for i in range(NX):
        for j in range(NY):
            m += foot().translate([(i-(NX-1)/2)*42, (j-(NY-1)/2)*42, 0])
    F = FLOOR
    ring = box(-X, X, -Y, -pd/2, F-.5, F+LIP) + box(-X, X, pd/2, Y, F-.5, F+LIP)
    ring += box(-X, X, -Y, Y, F-.5, F+RIM)
    # rear side posts with a sloped front edge
    y0 = pd/2-POST_LEN
    prof = CrossSection([[[y0, F-.5], [Y, F-.5], [Y, F+POST], [y0+5, F+POST], [y0, F+POST-9]]])
    side = prof.extrude(12).rotate([90, 0, 90])          # (y,z) profile, extruded along +x
    ring += side.translate([X-12, 0, 0]) ^ box(0, X, y0, pd/2, 0, 99)
    ring += side.translate([-X, 0, 0]) ^ box(-X, 0, y0, pd/2, 0, 99)
    for s in (-1, 1):
        a, b = sorted((s*X, s*(pw/2-RET)))
        ring += box(a, b, pd/2-.01, Y, F-.5, F+RET_H)
        a, b = sorted((s*X, s*pw/2))                      # post wraps round the corner full height
        ring += box(a, b, pd/2-.01, Y, F-.5, F+POST)
    ring = ring ^ slab(ox, oy, 3.75, 0, 99)
    # charger-shaped pocket, plus lead-in on lips and posts
    c = [[-pw/2, 80], *[[-pw/2+R_IN-R_IN*np.cos(a), R_IN-R_IN*np.sin(a)] for a in np.linspace(0, np.pi/2, 33)],
         *[[pw/2-R_IN+R_IN*np.sin(a), R_IN-R_IN*np.cos(a)] for a in np.linspace(0, np.pi/2, 33)], [pw/2, 80]]
    pocket = CrossSection([c]).extrude(pd).rotate([90, 0, 0]).translate([0, pd/2, F])
    L = .8
    def lead(z, yext, xext): 
        return hull(box(-pw/2, pw/2, -pd/2, pd/2, z-L, z-L+.001),
                    box(-pw/2-xext, pw/2+xext, -pd/2-yext, pd/2+yext, z, z+.001))
    ring -= pocket
    ring -= lead(F+POST, 0, L)
    ring -= lead(F+LIP, L, 0) ^ (box(-pw/2+RET, pw/2-RET, 0, 99, 0, 99) + box(-99, 99, -99, 0, 0, 99))
    return m + ring

def charger():
    """Stand-in body for fit checks (measured ~10.5 mm edge radius)."""
    return rr(W, H, 10.5).extrude(D).rotate([90, 0, 0]).translate([0, D/2, FLOOR+H/2+.01])

def tm(m):
    g = m.to_mesh(); return trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=True)

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    t = tm(build()); t.export(os.path.join(here, "anker-a91c8-cradle-3x2.stl"))
    print("size", t.extents.round(2), "watertight", t.is_watertight, "bodies", t.body_count, "cm3", round(t.volume/1000, 1))
