"""Measure the local right-foot pixel scale with fixed soles; check it on held poses and walks."""
import argparse
import base64
import csv
import json
from pathlib import Path
import zlib

import numpy as np


def right_marker_centre(image, source_y, threshold):
    """Midpoint of the two interpolated white edges on a fixed preview row, in source pixels."""
    raw = base64.b64decode(image['pixels_gray8_base64'], validate=True)
    if zlib.crc32(raw) != image['crc32']:
        raise ValueError('Preview CRC mismatch')
    pixels = np.frombuffer(raw, np.uint8).reshape(image['height'], image['width'])
    scale = image['source_width']/image['width']
    line = pixels[round(source_y*image['height']/image['source_height'])].astype(float)
    seed = round(image['right']['x']/scale)
    if line[seed] <= threshold:
        raise ValueError('Right marker is not bright at the recorded position')
    left, right = seed, seed
    while left>0 and line[left-1]>threshold:
        left-=1
    while right+1<len(line) and line[right+1]>threshold:
        right+=1
    if left==0 or right==len(line)-1:
        raise ValueError('Marker extends beyond preview')
    x1=left-1+(threshold-line[left-1])/(line[left]-line[left-1])
    x2=right+(threshold-line[right])/(line[right+1]-line[right])
    return scale*(x1+x2)/2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--validate', type=Path, help='independent pose session; apply the original fitted curve unchanged')
    parser.add_argument('walk', nargs='*', help='decoded run parent and end times: path=video_end,free_log_end')
    args = parser.parse_args()
    poses = json.loads(args.poses.read_bytes())
    base = poses['baseline']['summary']
    rows = [p for p in poses['poses'] if p['comparison']['planar_check']]
    if len(rows)<2:
        raise ValueError('Need at least two held poses for the withheld-pose check.')
    dx = np.array([base['right_x']-p['summary']['right_x'] for p in rows])
    truth = np.array([-p['comparison']['delta']['roll_deg'] for p in rows])
    measured = np.array([p['comparison']['delta']['right_deg'] for p in rows])
    accel = np.array([-p['comparison']['delta']['accel_roll_deg'] for p in rows])
    slope = float(dx@truth/(dx@dx))
    withheld = []
    for i in range(len(dx)):
        use = np.arange(len(dx)) != i
        withheld.append(float(dx[i]*(dx[use]@truth[use])/(dx[use]@dx[use])-truth[i]))
    low = min(p['summary']['right_x'] for p in rows)
    high = base['right_x']
    points = np.asarray(poses['baseline']['frames'][0]['calibration']['right_points'])

    def adjustment(x):
        # Continuous change within the measured span. Retain factory slopes outside it.
        x = np.clip(x, low, high)
        j = np.clip(np.searchsorted(points[:,0],x)-1,0,len(points)-2)
        old = points[j,1]+(x-points[j,0])*(points[j+1,1]-points[j,1])/(points[j+1,0]-points[j,0])
        return -slope*(x-high)-old

    result = dict(local_deg_per_px=slope, right_pixel_span=[low,high],
                  old_residual_deg=(measured-truth).tolist(), withheld_residual_deg=withheld,
                  old_accel_residual_deg=(measured-accel).tolist(),
                  new_accel_residual_deg=(slope*dx-accel).tolist(), runs={})
    def paired_gaps(session):
        # One exposure supplies both marker positions. Remove the starting offset
        # and preserve any difference between the legs after they move.
        def frame_gaps(record):
            return np.array([[f['right_deg']-f['left_deg'],
                              f['right_deg']+adjustment(f['right']['x'])-f['left_deg']]
                             for f in record['frames'] if f['right_valid'] and f['left_valid']]).reshape(-1,2)
        aligned=frame_gaps(session['baseline'])
        if len(aligned)==0:
            raise ValueError('No valid simultaneous marker pair in the baseline')
        baseline=aligned.mean(axis=0)
        return [(frame_gaps(p)-baseline).tolist() for p in session['poses']]

    result['paired_gaps_deg_raw_corrected']=paired_gaps(poses)
    if args.validate:
        validation = json.loads(args.validate.read_bytes())
        ref = validation['baseline']
        if not np.array_equal(points,ref['frames'][0]['calibration']['right_points']):
            raise ValueError('Validation firmware uses a different camera calibration')
        evaluated = []
        for index,pose in enumerate(validation['poses'],1):
            delta = pose['comparison']['delta']
            x = pose['summary']['right_x']
            corrected = delta['right_deg'] + adjustment(x) - adjustment(ref['summary']['right_x'])
            ev = dict(pose=index, planar=pose['comparison']['planar_check'], expected_deg=-delta['roll_deg'],
                      expected_gravity_deg=-delta['accel_roll_deg'], right_deg=delta['right_deg'],
                      left_deg=delta['left_deg'], corrected_right_deg=float(corrected), right_x=x)
            if ref.get('image') and pose.get('image'):
                a,b=ref['image'],pose['image']
                yr,yp=a['right']['scan_y'],b['right']['scan_y']
                ev['row_shift_px']=[right_marker_centre(b,yr,q)-right_marker_centre(b,yp,q)
                                     for q in (120,150,180)]
                right_marker_centre(a,yr,150)  # Verify the reference image too.
            evaluated.append(ev)
        result['heldout_session'] = evaluated
        result['heldout_paired_gaps_deg_raw_corrected']=paired_gaps(validation)
    if all(p.get('image',{}).get('pixels_gray8_base64') for p in [poses['baseline'],*rows]):
        image_test=[]
        for threshold in (120,150,180):
            for p in rows:
                a,b=poses['baseline']['image'],p['image']
                ya,yb=a['right']['scan_y'],b['right']['scan_y']
                x0=right_marker_centre(a,ya,threshold)
                measured_shift=x0-right_marker_centre(b,yb,threshold)
                fixed_shift=x0-right_marker_centre(b,ya,threshold)
                image_test.append(dict(threshold=threshold,reference_y=ya,pose_y=yb,
                    selected_shift_px=measured_shift,fixed_shift_px=fixed_shift))
        result['right_marker_rows']=image_test
    for spec in args.walk:
        dirname,ends = spec.rsplit('=',1)
        video_end,log_end = map(float,ends.split(','))
        folder = Path(dirname)
        meta = json.loads((folder/'decoded/metadata.json').read_bytes())
        epoch = meta['v46n_imu_acquisition']['epoch_us']
        with (folder/'decoded/foot_angles.csv').open() as f:
            frames = {int(r['frame_us']):[float(r[k]) for k in ('left_deg','right_deg','right_x')]
                      for r in csv.DictReader(f) if all(r[k]=='True' for k in
                      ('frame_valid','timestamp_valid','zero_ready','right_valid','left_valid',
                       'right_control_range_ok','left_control_range_ok'))}
        stamps = sorted(frames)
        t = (np.array(stamps)-epoch)*1.e-6
        left,right,x = np.array([frames[s] for s in stamps]).T
        baseline = (t>=-.35)&(t<0)
        if not np.any(baseline):
            raise ValueError('Walking log lacks a pre-start baseline')
        imu = json.loads((folder/f'walk-{folder.name}.json').read_bytes())
        cycles = json.loads((folder/'video/floor-summary.json').read_bytes())['145']['cycles']
        output = {}
        for name,angle in [('installed',right),('local',right+adjustment(x))]:
            sep = 80.8*np.deg2rad(left-angle-np.median(left[baseline])+np.median(angle[baseline]))

            def lead(a,b,sign):
                mask=(t>=a)&(t<b)
                if np.count_nonzero(mask)<4 or np.max(np.diff(np.r_[a,t[mask],b]))>.075:
                    return None
                return float(np.partition(sign*sep[mask],-2)[-2])

            pairs = []
            for c in cycles:
                if not 0<c['start']<c['end']<=video_end:
                    continue
                l,r=lead(c['start'],c['mid'],1),lead(c['mid'],c['end'],-1)
                if l is not None and r is not None:
                    pairs.append([r-l,c['rightlead']-c['leftlead']])
            weak = []
            for v in imu['controller_observation']['timing_probe']['visits'][:-1]:
                if v['side']!='right' or v['start_s']<3.05 or v['relative_foot_lead_proxy_mm'] is None:
                    continue
                if v['relative_foot_lead_proxy_mm']>=4:
                    continue
                h=next((h for h in imu['half_cycles'] if h['start_s']==v['central_crossing_s'] and
                        h['expected_swing']=='right'),None)
                if h and h['end_s']<=log_end:
                    weak.append(lead(h['start_s'],h['end_s'],-1))
            output[name]=dict(video_pairs=pairs,original_short_right_mm=weak)
        result['runs'][folder.name]=output
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')


if __name__=='__main__':
    main()
