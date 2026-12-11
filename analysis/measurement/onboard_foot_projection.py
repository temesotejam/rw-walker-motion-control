"""Project the current aligned legs into the onboard camera; validate on a separate pose file."""
import argparse
import base64
import csv
import hashlib
import json
import zlib
from pathlib import Path

import cv2
import numpy as np


def sole_geometry(stl):
    data = stl.read_bytes()
    if hashlib.sha256(data).hexdigest() != '2dc8ca275d80f4f22e60264df5b5d68f286acdd8f2359db0fc3ff0abe6f5fc2d':
        raise ValueError('The edge correspondences are for Assembly 1 (2).stl')
    dtype = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    pts = np.unique(np.frombuffer(data, dtype=dtype, offset=84)['v'].reshape(-1, 3), axis=0)
    # The front face has the clean upper/lower sole profiles. The rear has
    # additional square details at the two white patches.
    face = pts[(pts[:, 0]<0) & (abs(pts[:, 1]+21)<.001) & (pts[:, 2]<-83)]
    pairs = face[np.argsort(abs(face[:, 0]))].reshape(8, 2, 3)
    top = pairs[np.arange(8), pairs[:, :, 2].argmax(axis=1)]
    bottom = pairs[np.arange(8), pairs[:, :, 2].argmin(axis=1)]
    def height(points, x):
        return np.interp(abs(x), abs(points[:, 0]), points[:, 2])
    profile=bottom[:,[0,2]].astype(float)
    cx,cz,k=np.linalg.lstsq(np.c_[2*profile,np.ones(len(profile))],
                            np.sum(profile**2,axis=1),rcond=None)[0]
    centre_z=cz-np.sqrt(k+cx**2+cz**2-(-25.-cx)**2)
    # The inner 7 mm square runs from Y=25 to 32 when the feet are aligned.
    patch = pts[(pts[:, 0]<0) & (abs(pts[:, 1]-25)<.001) &
                (abs(pts[:, 0])<15) & (pts[:, 2]<-90)]
    assert len(patch)>=4
    x = -.5*(patch[:,0].min()+patch[:,0].max())
    z = .5*(patch[:,2].min()+patch[:,2].max())
    markers = np.array([[x,28.5,z],[-x,28.5,z]])
    return lambda x: height(top, x), -12.-centre_z,markers


def unpack_image(record):
    im = record['image']
    raw = base64.b64decode(im['pixels_gray8_base64'], validate=True)
    assert zlib.crc32(raw) == im['crc32'] and im['source_width']==320
    return np.frombuffer(raw, np.uint8).reshape(im['height'], im['width'])


# Source pixels manually read from the neutral image only. The four points
# on the longitudinal inner edges constrain distance to a line, not position along it.
INNER = [[(40.,121.), (184.,114.)], [(40.,163.), (184.,161.)]]
REAR = [(241.,113.), (236.,160.)]
BASE = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., -1.]])
PP = np.array([159.5, 119.5])


def fit_view(top, centre, markers, uv, edge_shift=0.):
    def projection(p, xyz):
        rot = cv2.Rodrigues(p[:3])[0] @ BASE
        q = (np.asarray(xyz)-centre) @ rot.T
        return PP + p[3]*q[..., :2]/q[..., 2, None]

    def residual(p):
        result = []
        for j, x in enumerate([5., -5.]):
            line = [[x,y,top(x)] for y in [-21.,33.]]
            a,b = projection(p, line)
            t = b-a
            for point in INNER[j]:
                v = np.array(point)+[0, (-1 if j==0 else 1)*edge_shift]-a
                result.append((t[0]*v[1]-t[1]*v[0])/np.linalg.norm(t))
            result.extend((b-REAR[j])/[2.,2.])  # Rear corners are less distinct.
        result.extend((projection(p,markers)-uv).ravel())
        return np.array(result)

    p = np.array([0.,0.,0.,420.])
    for _ in range(18):
        e = residual(p)
        delta = np.array([1.e-5]*3+[.01])
        jac = np.column_stack([(residual(p+d)-e)/d[i] for i,d in enumerate(np.diag(delta))])
        step = np.linalg.lstsq(jac, e, rcond=None)[0]
        p -= step
        if np.linalg.norm(step)<1.e-8:
            break
    return p, lambda xyz: projection(p,xyz)


def predict(top, centre, baseline, angles, markers, edge_shift=0.):
    centers_uv = []
    for side in ('right','left'):
        # Use the white patch centre, not the detector scan row, to locate the
        # material point. X below is subsequently anchored to the actual tracker.
        image = unpack_image(baseline)
        _, _, stats, centers = cv2.connectedComponentsWithStats((image>150).astype('uint8'))
        row = baseline['image'][side]['scan_y']
        x = baseline['summary'][side+'_x']
        uv = min((2*c+.5 for c,s in zip(centers[1:],stats[1:]) if s[-1]>35),
                 key=lambda c: np.linalg.norm(c-[x,row]))
        centers_uv.append(uv)
    p, project = fit_view(top, centre, markers, centers_uv, edge_shift)
    result = []
    for beta in angles:
        r = cv2.Rodrigues(np.array([-np.radians(beta),0.,0.]))[0]
        hinge = np.array([0.,6.,-12.])
        pos = markers
        result.append((project((pos-hinge) @ r.T+hinge)-project(pos))[:,0])
    return np.array(result), p, project(markers)-centers_uv


def data(record):
    base = record['baseline']['summary']
    poses = [p for p in record['poses'] if p['comparison']['planar_check']]
    angles = np.array([-p['comparison']['delta']['roll_deg'] for p in poses])
    zero = np.array([base[s+'_x'] for s in ('right','left')])
    dx = np.array([[p['summary'][s+'_x'] for s in ('right','left')] for p in poses])-zero
    return angles,zero,dx


def legacy(points,x):
    pts = np.array(points)
    i = np.clip(np.searchsorted(pts[:,0],x)-1,0,len(pts)-2)
    return pts[i,1]+(x-pts[i,0])*(pts[i+1,1]-pts[i,1])/(pts[i+1,0]-pts[i,0])


def walk_check(folder,lever,shift5):
    meta=json.loads((folder/'metadata.json').read_bytes())
    epoch=meta['v46n_imu_acquisition']['epoch_us']
    valid=('frame_valid','timestamp_valid','zero_ready','right_valid','left_valid',
           'right_control_range_ok','left_control_range_ok')
    with (folder/'foot_angles.csv').open() as f:
        rows={int(row['frame_us']):row for row in csv.DictReader(f) if all(row[k]=='True' for k in valid)}
    t=(np.array(list(rows))-epoch)*1.e-6
    base=(t>-.35)&(t<0)
    walk=(t>=0)&(t<30)
    result={}
    for i,s in enumerate(('right','left')):
        x,angle=np.array([[float(row[s+'_x']),float(row[s+'_deg'])] for row in rows.values()]).T
        x0=np.median(x[base])
        apparent=lever*np.sin(np.radians(angle[walk]-np.median(angle[base])))>8.
        result[s]=dict(before_zero_frames=int(base.sum()),zero_px=x0,walk_frames=int(walk.sum()),
                       above_8mm_equivalent=int(apparent.sum()),within_5deg_pixel_excursion=int(
                           (apparent & (x0-x[walk]<=shift5[i]) & (x0-x[walk]>=0)).sum()))
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for key in ('stl','poses','heldout','output'):
        ap.add_argument(key,type=Path)
    ap.add_argument('--walk',type=Path,action='append',default=[],help='decoded walk directory')
    args=ap.parse_args()
    train,test=[json.loads(f.read_bytes()) for f in [args.poses,args.heldout]]
    top,lever,markers=sole_geometry(args.stl)
    # Approximate optical centre: XY of the concentric body opening; depth is
    # a hypothesis within the module housing. No independently calibrated lens K.
    centre=np.array([0.,22.084,-4.])
    ref=train['baseline']
    if ref['image']['crc32']!=734265407:
        raise ValueError('Use the neutral image corresponding to the manually identified sole edges')
    t,zero,dx=data(train)
    other,zero2,dx2=data(test)
    beta=np.arange(0.,5.01,.25)
    n,m=len(t),len(other)
    shifts,p,residual=predict(top,centre,ref,np.r_[t,other,beta],markers)
    fitted=(shifts[:n]*dx).sum(axis=0)/(shifts[:n]**2).sum(axis=0)
    validation=shifts[n:n+m]
    bare=shifts[n+m:]; scaled=bare*fitted
    cal=ref['frames'][0]['calibration']
    fw=np.column_stack([legacy(cal[s+'_points'],zero[i]+bare[:,i])-legacy(cal[s+'_points'],zero[i])
                        for i,s in enumerate(('right','left'))])
    output=dict(source_px=zero.tolist(),second_zero_px=zero2.tolist(),
                centre_assumed_mm=centre.tolist(),effective_f_px=p[3],
                rotation_vector_rad=p[:3].tolist(),marker_xyz_mm=markers.tolist(),
                neutral_image_residual_px=residual.tolist(),
                scale=fitted.tolist(),validation_angle=other.tolist(),
                observed_validation_shift=dx2.tolist(),validation_geometry_error_px=(validation-dx2).tolist(),
                validation_adjusted_error_px=(validation*fitted-dx2).tolist(),train_angles=t.tolist(),
                rows=[dict(beta=b,sole_mm=lever*np.sin(np.radians(b)),geometry_x=(zero+a).tolist(),
                           adjusted_x=(zero+d).tolist(),legacy_relative_deg=v.tolist())
                      for b,a,d,v in zip(beta,bare,scaled,fw)])
    # These are selected geometry sensitivities, not a statistical confidence interval.
    alternatives=[]
    for offset,edge in [([0,0,0],-2),([0,0,0],2),([0,-3,0],0),([0,3,0],0),([0,0,-4],0),([0,0,4],0)]:
        guess,_,_=predict(top,centre+offset,ref,[5.],markers,edge)
        alternatives.append((zero+guess[0]).tolist())
    output['geometry_5deg_sensitivities_px']=alternatives
    output['walks']={folder.parent.name:walk_check(folder,lever,-bare[-1]) for folder in args.walk}
    args.output.write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf-8')


if __name__=='__main__':
    main()
