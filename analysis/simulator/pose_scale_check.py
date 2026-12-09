"""Measure the local right-foot pixel scale with fixed soles; check it on held poses and walks."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('poses', type=Path)
    parser.add_argument('output', type=Path)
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
