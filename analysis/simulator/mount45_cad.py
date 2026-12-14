"""Regenerate the mount45 rigid-body constants from the private binary STL and suspension lines.

Millimetres, kilograms. origin = aligned hinge midpoint. No images/meshes needed for replay.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def suspension():
    # 12 Dec 2026. Slopes corrected for the local plumb direction. Fourth pin is
    # a projection of the operator's mark. X in the frontal photograph is image-right.
    angles = np.deg2rad([17.70525334, -18.24514734, 25.02828628, 130.66081636])
    c, s = np.cos(angles), np.sin(angles)
    a = np.array([[c[0], 0., s[0]], [c[1], 0., s[1]], [0., c[2], -s[2]], [0., c[3], -s[3]]])
    b = np.array([-16*c[0]+74*s[0], 16*c[1]+74*s[1], 0., a[3, 1:] @ [-6.52032904, 39.19851878]])
    whole = np.linalg.lstsq(a, b, rcond=None)[0]
    # A/B pivots, leg side plane. The vertical coordinate here alone points down.
    t = np.deg2rad([18.99293521, 18.33643693, -63.28154983, -63.63469046])
    h = np.c_[np.cos(t), -np.sin(t)]
    rhs = np.r_[0., 0., h[2:] @ [47.63139725, 27.5]]
    leg = np.linalg.lstsq(h, rhs, rcond=None)[0]
    return dict(photo_xyz_mm=whole, leg_rear_down_mm=leg, body_residual_mm=a@whole-b,
                leg_residual_mm=h@leg-rhs, first_three_mm=np.linalg.solve(a[:3], b[:3]))


def components(path):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != 'f6ae47881cd7a491ad692105edb641290ba4967bc147a19c2b30bcbf53f66b24':
        raise ValueError('Expected the aligned-reference Assembly 1 (3).stl export')
    tri = np.frombuffer(raw, dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')], offset=84)['v'].astype(float)
    ids = np.unique(tri.reshape(-1,3), axis=0, return_inverse=True)[1].reshape(-1,3)
    parent = list(range(len(tri)))
    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    seen, groups = {}, {}
    for i, (a,b,c) in enumerate(ids.tolist()):
        for u,v in ((a,b),(b,c),(c,a)):
            j = seen.setdefault((min(u,v),max(u,v)),i)
            parent[root(i)] = root(j)
    for i in range(len(tri)):
        groups.setdefault(root(i),[]).append(i)
    return [tri[g] for g in sorted(groups.values(),key=len,reverse=True)]


def clip(v, below):
    # Cut at a narrow neck between the screw and sole. Clipped faces on the
    # horizontal cut contribute zero to the tetrahedra based on this same plane.
    take = v[:,:,2] <= -68. if below else v[:,:,2] >= -68.
    full = v[take.all(1)]
    extra = []
    for face,inside in zip(v[take.any(1)&~take.all(1)],take[take.any(1)&~take.all(1)]):
        poly = []
        for i in range(3):
            a,b = face[i-1],face[i]
            if inside[i-1] != inside[i]:
                poly.append(a+(b-a)*((-68.-a[2])/(b[2]-a[2])))
            if inside[i]:
                poly.append(b)
        extra.extend([[poly[0],poly[i],poly[i+1]] for i in range(1,len(poly)-1)])
    return np.concatenate([full,np.array(extra).reshape(-1,3,3)])


def moments(tri, target=None):
    # Exact degree-three tetrahedron quadrature. Density affine in Y,Z
    # matches the photographed first moments without inventing a PLA infill.
    apex = np.array([0.,0.,-68.])
    a,b,c = (tri-apex).transpose(1,0,2)
    volume = np.einsum('ij,ij->i',a,np.cross(b,c))/6
    corners = np.concatenate([np.broadcast_to(apex,(len(tri),1,3)),tri],axis=1)
    x = np.concatenate([corners.mean(1,keepdims=True),corners.sum(1,keepdims=True)/6+corners/3],axis=1).reshape(-1,3)
    w = (volume[:,None]*np.array([-.8,.45,.45,.45,.45])).ravel()
    if w.sum() <= 0:
        raise ValueError('Check mesh orientation')
    w /= w.sum()
    if target is not None:
        yz = x[:,1:] - w@x[:,1:]
        v = np.linalg.solve(yz.T@(w[:,None]*yz),target-w@x[:,1:])
        if np.min(1+(tri.reshape(-1,3)[:,1:]-w@x[:,1:])@v) <= 0:
            raise ValueError('Nonphysical density')
        w *= 1+yz@v
    centre = w@x
    cov = (x-centre).T@(w[:,None]*(x-centre))
    if np.linalg.eigvalsh(cov).min() <= 0:
        raise ValueError('Nonphysical moment tensor')
    return centre,(np.eye(3)*np.trace(cov)-cov)*1e-6


def identify(path):
    parts = components(path)
    out = suspension()
    def ring(i,axis,plane,point,radius,minimum=140):
        v=np.unique(parts[i].reshape(-1,3),axis=0)
        face=np.delete(v[np.isclose(v[:,axis],plane,atol=1e-5,rtol=0)],axis,axis=1)
        if (abs(np.linalg.norm(face-point,axis=1)-radius)<.001).sum()<minimum:
            raise ValueError(f'Suspension landmark mismatch at {i}, {plane}, {point}')
    for x in (-16.,16.):
        ring(1,1,parts[1][:,:,1].max(),[x,62.],2.)
    for i,x in [(2,51.),(3,-51.)]:
        for p in [[-.25,5.5],[11.75,5.5]]:
            ring(i,0,x,p,1.6)
        ring(i,0,x,[6.,-12.],9.,90)  # open bearing arc, 93 vertices
    for x,y,z in [(-56,6.,-12.),(-56,53.631397,-39.5),(-45,6.,-73.)]:
        ring(4,0,x,[y,z],1.75)
    body=np.concatenate([p for i,p in enumerate(parts) if i not in (4,5)])-[0.,6.,-12.]
    out['body_unit_m2']=moments(body)[1]
    legs=[]
    for part in parts[4:6]:
        v=part.copy()
        fore=v[v[:,:,2]<-80,1]
        v -= [0.,.5*(fore.max()+fore.min()),-12.]
        legs.append(v)
    for idx,side in enumerate(('left','right')):
        # Keep the original leg; exchange and turn only the distal piece.
        upper=clip(legs[idx],False)
        foot=clip(legs[1-idx],True)*[-1.,-1.,1.]
        limb=np.concatenate([upper,foot])
        yz=out['leg_rear_down_mm']*[1.,-1.]
        pos,tensor=moments(limb,yz)
        out[side+'_centre_mm']=pos
        out[side+'_unit_m2']=tensor
        v=foot.reshape(-1,3)
        x=np.abs(v[:,0])
        np.testing.assert_allclose([x.min(),x.max(),v[:,1].min(),v[:,1].max()],[5,45,-27,27],atol=1e-4)
        depth=67.09089-np.sqrt(150.5**2-x*x)
        err=v[:,2]-depth
        # The low points of both longitudinal edges lie on the same circle.
        for edge in [-27.,27.]:
            span=np.unique(x[(abs(v[:,1]-edge)<.001)&(abs(err)<.001)])
            if len(span)<7 or err.min()<-.001:
                raise ValueError('Unexpected lower profile')
        out[side+'_arc_min_mm']=v[:,2].min()
        if np.sign(pos[0]) != 2*idx-1:
            raise ValueError('Changed leg identity')
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('stl',type=Path)
    print(json.dumps(identify(p.parse_args().stl),default=lambda x:x.tolist(),indent=2))
