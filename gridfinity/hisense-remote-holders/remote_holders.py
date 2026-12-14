"""Gridfinity reclined holders: each remote lies on its long edge, face up and leaning back.
Top of the remote to the left, thick (battery) end to the right.
pip install manifold3d trimesh numpy lxml networkx scipy ;  python remote_holders.py
Axes: x = along the remote, y = depth (front at -y), z = up. All mm."""
import os
import numpy as np, trimesh
from manifold3d import Manifold, CrossSection

LEAN  = 25.0     # degrees back from vertical
TOP   = 30.0     # block height
COVER = 10.0     # how much of the face the front edge hides
REMOTES = {      # units long, width, slot length, thin end, thick end
    "soundbar":  dict(units=4, width=39.0, length=151.8, slot=153.4, thin=9.7,  thick=21.0),
    "projector": dict(units=5, width=41.9, length=175.0, slot=180.0, thin=15.1, thick=28.5),
}
SLACK_THICK = 0.8
SLACK_THIN  = 3.0   # roomier, so the hump can start anywhere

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

C, S = np.cos(np.radians(LEAN)), np.sin(np.radians(LEAN))
Y = 41.5/2

def wedge(L, thin, thick, full, height):
    """Plan shape of the slot: face side at y=0, back at y=t(x). Full depth over the right part."""
    return CrossSection([[[-L/2, 0], [L/2, 0], [L/2, thick], [L/2-full*L, thick], [-L/2, thin]]]).extrude(height)

def offset_y(t):
    """Centre the tilted slot between front and back walls."""
    s = COVER + t*S/C
    return -(t*C + s*S)/2

def place(m, t):
    return m.rotate([-LEAN, 0, 0]).translate([0, offset_y(t), TOP-COVER*C])

def build(r):
    n, t = r["units"], r["thick"]+SLACK_THICK
    m = slab(n*42-.5, 2*Y, 3.75, 4.75, TOP-.8)
    m += hull(thin(n*42-.5, 2*Y, 3.75, TOP-.8), thin(n*42-2.1, 2*Y-1.6, 2.95, TOP-.001))   # bevelled top edge
    for i in range(n):
        m += foot().translate([(i-(n-1)/2)*42, 0, 0])
    return m - place(wedge(r["slot"], r["thin"]+SLACK_THIN, t, .6, 120), t)

def remote(r, hump=.45, length=None, dy=0.0):
    """Stand-in: thick over the right `hump` fraction, ramping to thin at the left; rests on the back wall."""
    L, t = length or r["length"], r["thick"]+SLACK_THICK
    m = CrossSection([[[-L/2, 0], [L/2, 0], [L/2, r["thick"]], [L/2-hump*L, r["thick"]], [-L/2, r["thin"]]]]).extrude(r["width"])
    return place(m.translate([0, SLACK_THICK/2+dy, .02]), t)

def tm(m):
    g = m.to_mesh(); return trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=True)

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    for k, r in REMOTES.items():
        t = tm(build(r)); t.export(os.path.join(here, f"{k}-remote-holder-{r['units']}x1.stl"))
        print(k, "size", t.extents.round(2), "watertight", t.is_watertight, "bodies", t.body_count, "cm3", round(t.volume/1000, 1))
