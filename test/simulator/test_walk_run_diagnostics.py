import importlib.util
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zlib


has_physics = all(importlib.util.find_spec(lib) is not None for lib in ('mujoco', 'numpy'))
if has_physics:
    import numpy as np

    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'analysis/simulator'))
    import walk_run_diagnostics as diag
    import convert_rwlog_to_csv as converter


def write_decision_log(path, block, decisions, writes, build_id='PC fixture', energy=None):
    """Construct a v56 transport independently of the decoder's extension struct constants."""
    whole = block['policy'] in ('step_energy_whole_body_v3','step_energy_support_work_v4','step_energy_rocker_work_v5')
    row_bytes = 160 if whole else 144
    if block['policy'] in ('step_energy_grid_v1','step_energy_grid_v2','step_energy_grid_v3'):
        row_bytes=184 if block['revision']==3 else 160
    metadata = json.dumps({'diagnostic_build_id':build_id,'step_energy_audit':block,
                           'walking_energy':energy or {'revision':block['policy'],
                                             'control_math_revision':{'step_energy_grid_v3':27,'step_energy_grid_v2':26,'step_energy_grid_v1':25,
                                                                      'step_energy_rocker_work_v5':25,'step_energy_support_work_v4':24,'step_energy_whole_body_v3':23,
                                                                      'step_energy_transfer_v2':22}.get(block['policy'],21),
                                             'target_step_proxy_mm':8,'roll_energy_reference_deg':7.3}}).encode()
    sample = bytes(struct.calcsize(converter.SAMPLE_FORMAT_V56))
    driver_data = b''.join(struct.pack('<IIhBB', *w) for w in writes)
    decision_data = (decisions if isinstance(decisions, bytes) else
                     b''.join(struct.pack('<6d14fIIiIIIIIhhHbb'+('4f' if whole else ''), *d) for d in decisions))
    hsize = struct.calcsize(converter.HEADER_FORMAT)
    samples = hsize + len(metadata)
    summaries = samples + len(sample)
    events = summaries + len(driver_data)
    end = events + len(decision_data)
    h = dict(magic=b'RWLOG01\0',format_version=56,header_size=hsize,run_id=2,run_start_us=block['epoch_boot_us'],
             metadata_json_size=len(metadata),sample_count=1,log_sample_size=len(sample),summary_count=len(writes),
             event_count=len(decision_data)//row_bytes,event_row_size=row_bytes,summary_row_size=12,flags=1,samples_offset=samples,
             summaries_offset=summaries,events_offset=events,crc_offset=end)
    data = struct.pack(converter.HEADER_FORMAT,*(h.get(k,0) for k in converter.HEADER_FIELDS))+metadata+sample+driver_data+decision_data
    path.write_bytes(data+struct.pack('<I',zlib.crc32(data)))


def build_wire_probe(folder, *, installed_step5=False, current_grid=False, grid_commit=None):
    root = Path(__file__).resolve().parents[2]
    if not current_grid or grid_commit:
        # Build the historical policies against which the Python model was
        # tested. Do not label the new return floor as an old timing probe.
        commit = grid_commit or ('f53e9f8197d4208d15007b93ee5440a755ba4c71' if installed_step5
                  else 'e52aa917dd0cbf419acc58e528791830d310907a')
        (folder/'walking').mkdir()
        headers = ['step_energy_log.h', 'walking/step_energy_policy.h', 'walking/whole_body_motion.h']
        if grid_commit:
            headers.extend(['walking/grid_shadow.h','walking/grid_line.h'])
        for path in headers:
            data = subprocess.check_output(['git', '-c', f'safe.directory={root.as_posix()}', '-C', str(root),
                                            'show', f'{commit}:src/{path}'])
            (folder/path).write_bytes(data)
    source = folder/'wire.cpp'
    source.write_text(r'''
#include "step_energy_log.h"
#include <fstream>
#include <iostream>
int main(int argc,char** argv) {
    if(argc!=2) return 2;
    std::ofstream out(argv[1],std::ios::binary);
    int sign; double left,right;
    if(!(std::cin>>sign>>left>>right)) return 3;
    step_energy::Policy policy;
    policy.reset(sign);
    policy.setAlignedFeet(left,right);
    step_energy::Sensors s{};
    whole_body::Motion motion;
    step_energy_log::Io io{};
    while(std::cin>>s.tick>>s.capture_us>>s.angle_rad>>s.rate_rad_s>>s.yaw_right_rad
          >>s.encoder_rpm>>s.left_rad>>s.right_rad>>io.left_sequence>>io.right_sequence
          >>motion.hip_mm_s>>motion.pitch_ahead_rad>>io.decision_us) {
        if(motion.hip_mm_s==-9999.f) motion.hip_mm_s=NAN;
        if(motion.pitch_ahead_rad==-9999.f) motion.pitch_ahead_rad=NAN;
        io.evaluated=true;
        auto d=policy.step(s,motion,io.decision_us);
        io.submit_called=io.submit_ok=true;  // Simulated queue. No driver result is fabricated.
        io.submitted_ma=static_cast<int16_t>(std::lround(d.output_ma));
        io.request_sequence=s.tick+1;
        auto row=step_energy_log::encode(s,d,io);
        out.write(reinterpret_cast<const char*>(&row),sizeof(row));
    }
    return out && std::cin.eof()?0:4;
}''',encoding='utf8')
    binary = folder/'wire.exe'
    subprocess.run(['g++','-std=c++17','-O2',f'-DGRID_LINE_TRIAL={int(current_grid)}','-I',str(root/'src'),
                    str(source),'-o',str(binary)],check=True)
    return binary


@unittest.skipUnless(has_physics, 'install optional simulator dependencies')
class WalkRunDiagnosticsTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
    def test_grid_v3_ramped_wire_return_and_limit(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            binary=build_wire_probe(folder,current_grid=True,
                                    grid_commit='3f3f8f0700ddb28dae1f11f2ad387d5b5cc26a7a')
            payload=folder/'rows.bin'
            for sign in (1,-1):
                lines=[f'{sign} 0 0','0 0 0 0 0 0 0 0 1 1 0 0 0']
                for tick,rpm in ((470,-516),(471,550),(472,-516)):
                    t=tick*5000
                    lines.append(f'{tick} {t} {-sign*np.pi/30} {sign*np.pi/6} 0 {sign*rpm} 0 0 2 2 0 0 {t}')
                subprocess.run([str(binary),str(payload)],input='\n'.join(lines)+'\n',text=True,check=True)
                self.assertEqual(payload.stat().st_size,4*184)
                block=dict(revision=3,policy='step_energy_grid_v3',available=True,start_sign=sign,period_us=5000,
                           initial_left_rad=0.,initial_right_rad=0.,epoch_boot_us=321000,seal_boot_us=2721000,
                           count=4,dropped=0,capacity=6000,write_count=0,write_dropped=0,write_capacity=6064)
                source=folder/'trial.rwlog'
                write_decision_log(source,block,payload.read_bytes(),[])
                with redirect_stdout(io.StringIO()):
                    converter.convert(source,folder)
                result=diag.step_observation(folder,{'step_energy_audit':block},dict(readback=diag.series({},1)),321000)
                rows=[dict(zip(result['decision_columns'],row)) for row in result['decisions']]
                self.assertEqual([r['submitted_ma']*sign for r in rows],[340,800,0,800])
                self.assertEqual(result['return_work_floor']['submitted_inward'],2)
                self.assertFalse(result['grid_shadow']['applied'])

    @unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
    def test_small_sway_wire_separates_timeout_from_real_motion(self):
        for rev, commit, cap in ((28,'cd6a9fc39387e84b1c0d7bc918d3379ffa2c391c',260),(29,None,400)):
            with self.subTest(revision=rev), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                binary = build_wire_probe(folder, current_grid=True, grid_commit=commit)
                payload = folder/'rows.bin'
                n = 181
                for sign in (-1,1):
                    lines = [f'{sign} 0 0']
                    for tick in range(n):
                        us = tick*5000
                        lines.append(f'{tick} {us} 0 0 0 0 0 0 {tick+1} {tick+1} 0 0 {us}')
                    subprocess.run([str(binary),str(payload)],input='\n'.join(lines)+'\n',text=True,check=True)
                    self.assertEqual(payload.stat().st_size,n*184)
                    block = dict(revision=3,policy='step_energy_grid_v3',available=True,start_sign=sign,period_us=5000,
                                 initial_left_rad=0.,initial_right_rad=0.,epoch_boot_us=321000,seal_boot_us=1226000,
                                 count=n,dropped=0,capacity=6000,write_count=0,write_dropped=0,write_capacity=6064)
                    source = folder/'trial.rwlog'
                    energy = dict(revision=block['policy'],control_math_revision=rev,launch_limit_mA=260,current_limit_mA=cap)
                    write_decision_log(source,block,payload.read_bytes(),[],energy=energy)
                    with redirect_stdout(io.StringIO()):
                        converter.convert(source,folder)
                    meta = json.loads((folder/'metadata.json').read_text(encoding='utf8'))
                    result = diag.step_observation(folder,meta,dict(readback=diag.series({},1)),321000)
                    report = result['small_sway']
                    self.assertNotIn('return_work_floor',result)
                    self.assertEqual((report['imu_extrema'],report['timeout_changes'],report['reversal_changes']),(0,3,0))
                    self.assertEqual(report['submitted_above_launch'],0)
                    i = result['decision_columns'].index('submitted_ma')
                    ma = [r[i]*sign for r in result['decisions']]
                    self.assertEqual(ma[:9],[30,60,90,120,150,180,210,240,260])
                    self.assertLessEqual(max(abs(np.diff(ma))),30)

    def test_motion_count_ignores_jitter_and_gaps(self):
        rows = [dict(tick=t,angle_rad=np.deg2rad(a),event=0,submit_ok=1,submitted_ma=0)
                for t,a in enumerate([0,1.2,1.1,1.2,.1,-1.,-.9,1.,-2.,-2.]) if t!=8]
        report = diag.small_sway_observation(rows,dict(current_limit_mA=400,launch_limit_mA=260))
        self.assertEqual(report['imu_extrema'],2)

    def test_grid_comparison_is_separate_from_actual_current(self):
        block = dict(revision=3,policy='step_energy_grid_v1',available=True,start_sign=1,period_us=5000,
                     initial_left_rad=0.,initial_right_rad=0.,epoch_boot_us=321000,seal_boot_us=420000,
                     count=1,dropped=0,capacity=6000,write_count=0,write_dropped=0,write_capacity=6064)
        row = bytearray(160)
        struct.pack_into('<f',row,80,float('nan'))  # live grid target absent
        struct.pack_into('<hhH',row,136,91,15,0xcc00)
        shadow=struct.pack('<IiffhHBBbB',44,0,.01,float('nan'),77,31,1,7,0,9)
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            for policy,rev,extension in (('step_energy_grid_v1',2,b''),('step_energy_grid_v1',3,shadow),
                                         ('step_energy_grid_v2',3,shadow),('step_energy_grid_v3',3,shadow)):
                block['policy']=policy
                struct.pack_into('<bb',row,142,1,64)
                block['revision']=rev
                source=folder/'fixture.rwlog'
                write_decision_log(source,block,bytes(row)+extension,[])
                with redirect_stdout(io.StringIO()):
                    converter.convert(source,folder)
                result=diag.step_observation(folder,{'step_energy_audit':block},dict(readback=diag.series({},1)),321000)
                recorded=dict(zip(result['decision_columns'],result['decisions'][0]))
                self.assertEqual(recorded['submitted_ma'],91)
                self.assertIsNone(recorded['sensor_replay_ma'])
                if policy in ('step_energy_grid_v2','step_energy_grid_v3'):
                    self.assertEqual(result['return_work_floor']['changed_raw'],1)
                    self.assertEqual(result['return_work_floor']['submitted_inward'],1)
                else:
                    self.assertNotIn('return_work_floor',result)
                if rev==2:
                    self.assertNotIn('grid_shadow',result)
                    continue
                self.assertEqual(recorded['grid_match'],'ambiguous')
                self.assertEqual(recorded['shadow_delta_ma'],-14)
                self.assertFalse(result['grid_shadow']['applied'])
                self.assertEqual(result['grid_shadow']['bearing_only'],1)
                self.assertEqual(result['grid_shadow']['received'],1)
                self.assertEqual(result['grid_shadow']['live_used'],0)

    @unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
    def test_missed_crossing_retains_support_and_foot_peak_does_not_cut_work(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)
            probe=build_wire_probe(dest, installed_step5=True)
            for sign in (-1,1):
                def evaluate(poses, hip_speed=0., wheel_rpm=0.):
                    lines=[f'{sign} 0 0']
                    for tick,angle,rate,leg in poses:
                        feet=(leg,0.) if sign>0 else (0.,leg)
                        lines.append(f'{tick} {tick*5000} {np.radians(sign*angle)} {sign*rate} 0 {wheel_rpm} '
                                     f'{np.radians(feet[0])} {np.radians(feet[1])} 1 1 {hip_speed} 0 {tick*5000}')
                    target=dest/'rows.bin'
                    subprocess.run([str(probe),str(target)],input='\n'.join(lines),text=True,check=True)
                    return [dict(zip(converter.WHOLE_BODY_FIELDS,r)) for r in
                            converter.WHOLE_BODY_DECISION.iter_unpack(target.read_bytes())]
                failed=evaluate([(0,-6.,.3,0.),(15,-2.,.3,0.),(32,-1.,-.1,0.)])
                self.assertEqual((failed[-1]['event'],failed[-1]['swing_side']),(4,sign))
                missed=[(0,-6.,.3,0.),(15,-2.,.3,0.),(32,-1.,-.1,0.)]
                for rpm,expected in ((-550.,sign),(454.,sign),(455.,-sign),(550.,-sign)):
                    row=evaluate(missed,wheel_rpm=sign*rpm)[-1]
                    self.assertEqual((row['event'],row['swing_side']),(4,expected))
                arrived=evaluate([(0,-6.,.3,0.),(15,-2.,.3,0.),(32,1.,-.1,0.)])
                self.assertEqual((arrived[-1]['event'],arrived[-1]['swing_side']),(1,-sign))
                poses=[(0,-6.,.3,0.),(15,-2.,.3,0.),(32,-1.,-.1,0.),(40,0.,.3,0.),(61,5.,.3,0.)]
                fast=evaluate(poses,16.)
                for speed in (0.,-10.,-9999.):
                    slow=evaluate(poses,speed)
                    self.assertLess(slow[0]['target_mj'],fast[0]['target_mj'])
                    for j in (2,3):
                        self.assertEqual(slow[j]['target_mj'],fast[j]['target_mj'])
                        self.assertEqual(slow[j]['submitted_ma'],fast[j]['submitted_ma'])
                    self.assertEqual((slow[4]['event'],slow[4]['swing_side']),(3,-sign))
                    self.assertLess(slow[4]['target_mj'],fast[4]['target_mj'])
                caps=[]
                for peak in (8.,10.,12.):
                    row=evaluate([(0,2.,.2,0.),(5,2.1,.2,peak)])[-1]
                    self.assertAlmostEqual(row['foot_ahead_mm'],80.8*np.radians(peak),places=4)
                    caps.append((row['work_cap_mj'],row['submitted_ma']))
                self.assertEqual(len(set(caps)),1)

    @unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
    def test_event_work_replay_both_start_directions_with_gaps_and_estimator_warmup(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            probe=build_wire_probe(root)
            total_marked=0
            for sign in (-1,1):
                rows=[f'{sign} .01 -.02']
                capture=seq=-1
                left,right=.01,-.02
                for tick in range(2000):
                    if tick%31 in (2,3):
                        continue
                    now=tick*5000+738
                    ts=tick*.005
                    if tick%4==0 and not 600<tick<690:
                        capture=max(0,tick*5000-24943)
                        seq+=1
                        amplitude=.006 if 1.5<ts<4.5 else .10
                        left=.01+amplitude*max(0.,np.sin(ts*7.))
                        right=-.02+.19*max(0.,-np.sin(ts*7.))
                    lean=sign*.14*np.sin(ts*7.) if ts<5. else 0.
                    rate=sign*.98*np.cos(ts*7.) if 0.<ts<5. else 0.
                    hip=8.+14.*np.sin(ts*3.) if .7<ts<6. else -9999.
                    pitch=.13*np.sin(ts*3.) if tick>5 else -9999.
                    # A late image must not replace a newer accepted exposure in either implementation.
                    delivered_capture=capture-80000 if capture>80000 and tick%47==3 else capture
                    rows.append(f'{tick} {delivered_capture} {lean} {rate} {.43*np.sin(ts)} {590.*np.sin(ts*6.)} '
                                f'{left} {right} {seq} {seq} {hip} {pitch} {now}')
                path=root/'decisions.bin'
                subprocess.run([str(probe),str(path)],input='\n'.join(rows),text=True,check=True)
                block=dict(revision=2,policy='step_energy_rocker_work_v5',available=True,start_sign=sign,period_us=5000,
                           initial_left_rad=.01,initial_right_rad=-.02,epoch_boot_us=1000000,seal_boot_us=11000000,
                           count=len(rows)-1,capacity=6000,dropped=0,write_count=0,write_dropped=0,write_capacity=6064)
                full=root/'test.rwlog'
                write_decision_log(full,block,path.read_bytes(),[],build_id='walking-support-transfer-v39-walk8-step6-timing1')
                with redirect_stdout(io.StringIO()):
                    converter.convert(full,root)
                arc=diag.step_observation(root,json.loads((root/'metadata.json').read_bytes()),dict(readback=diag.series({},1)),1000000)
                visits=arc['timing_probe']['visits']
                self.assertTrue(all(v['assignment']=='unknown' for v in visits))  # intentionally missing ticks
                total_marked+=sum(v['marked_ticks'] for v in visits)
                self.assertEqual(arc['validity_disagreements'],0)
                self.assertEqual(sum(arc['replay_discrete_disagreements'].values()),0)
                self.assertGreater(arc['sensor_replay']['count'],1700)
                self.assertEqual(arc['integer_submission_replay']['mismatched'],0)
                self.assertLess(arc['sensor_replay']['max_abs_ma'],.003)
                self.assertLess(arc['work_reconstruction']['max_abs_ma'],.003)
                for name,term in arc['replay_term_errors'].items():
                    self.assertLess(term['max_abs'],.001,name)
                out=[dict(zip(arc['decision_columns'],v)) for v in arc['decisions']]
                self.assertEqual(out[0]['submitted_ma'],sign*580)
                self.assertTrue(any(r['event']==4 for r in out))
                self.assertTrue(any(r['event'] in (1,2,3) for r in out))
                phases=arc['stationary_recovery']
                self.assertGreater(phases['reserve_ticks'],0)
                self.assertGreater(phases['return_work_ticks'],0)
                self.assertEqual(phases['return_left_ticks']+phases['return_right_ticks'],
                                 phases['reserve_ticks']+phases['return_work_ticks'])
            self.assertGreater(total_marked,0)

    @unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
    def test_rocker_v5_firmware_record_layout_and_decisions(self):
        tests = '1 0.01012345678912345 -.012\n0 0 .0003 .2 0 0 .01012345678912345 -.012 0 0 0 0 217\n4 5137 .033 .8 .001 521.22 .019 -.017 2 2 13 .02 20410\n'
        block = dict(revision=2,policy='step_energy_rocker_work_v5',available=True,start_sign=1,period_us=5000,
                     initial_left_rad=.01012345678912345,initial_right_rad=-.012,epoch_boot_us=321000,seal_boot_us=420000,
                     count=2,dropped=0,capacity=6000,write_count=0,write_dropped=0,write_capacity=6064)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            payload = folder/'rows.bin'
            subprocess.run([str(build_wire_probe(folder)),str(payload)],input=tests,text=True,check=True)
            self.assertEqual(payload.stat().st_size,320)
            source = folder/'fixture.rwlog'
            write_decision_log(source,block,payload.read_bytes(),[])
            with redirect_stdout(io.StringIO()):
                converter.convert(source,folder)
            archive = diag.step_observation(folder,{'step_energy_audit':block},dict(readback=diag.series({},1)),321000)
            self.assertEqual(archive['tick_timing']['internal_missing_ticks'],3)
            self.assertEqual(archive['decisions'][0][archive['decision_columns'].index('left_rad')],.01012345678912345)
            self.assertEqual(archive['replay_discrete_disagreements']['event'],0)
            self.assertEqual(archive['sensor_replay']['count'],2)
            for row in archive['decisions']:
                measured = dict(zip(archive['decision_columns'],row))
                self.assertLessEqual(measured['commanded_stroke_work_mj'],measured['work_cap_mj']+1.e-6)
                self.assertAlmostEqual(measured['target_mj']-measured['energy_mj']+measured['loss_mj']
                                       +measured['correction_mj']+measured['yaw_mj'],measured['work_mj'],places=5)
            self.assertLess(archive['sensor_replay']['max_abs_ma'],.001)
            self.assertEqual(archive['command_outcomes'],{'no_result_in_retained_writes':2})
            self.assertEqual(archive['integer_submission_replay']['compared'],2)
            self.assertEqual(archive['integer_submission_replay']['mismatched'],0)

    def test_new_policy_trace_and_asynchronous_io_are_separate(self):
        model = diag.step_model
        sink = []
        policy = model.StepEnergy(model.FROZEN,-1,sink.append)
        policy.set_aligned_feet(.015,-.02)
        epoch = 2**32-12000
        stamp = lambda us:(epoch+us) % 2**32
        decisions = []
        for i,(tick,request) in enumerate(((0,11),(1,0),(5,12),(6,13),(7,14),(8,15),(9,16),(9,0),(10,0),(12,0))):
            capture = -1 if not i else (tick//3)*15000+237
            sensors = (.009*i,.42-.08*i,.07*i,400.+16*i,.015+.01*i,-.02-.01*i)
            if i==8:
                sensors = (float('nan'),*sensors[1:])
            current = policy.command(tick, capture/5000. if capture>=0 else -1., *sensors[:4], np.array(sensors[4:]))
            row = sink.pop() if sink else None
            guard = (16 if i==1 else 256 if i==6 else 64 if not row else 0)
            bits = guard|(1<<10)|(bool(row)<<11)|(bool(row and row[4])<<12)|(bool(row and row[5])<<13)|(1<<14)|(bool(row)<<15)
            decisions.append((*sensors,*(row[12:] if row else (0.,)*14), tick,tick*5000+10,capture,
                              20+i,30+i,request,5,stamp(0),0 if i==1 else round(current),-20,bits,row[2] if row else 0,row[3] if row else 0))
        target_current = decisions[0][-5]
        writes = [(11,stamp(2300),target_current,1,6),(12,stamp(25100),0,0,1),(13,stamp(30100),0,0,3),
                  (14,stamp(35100),0,0,5),(90,stamp(37000),0,1,4),(91,stamp(43000),0,1,2)]
        block = dict(revision=1,policy='step_energy_frozen_v1',available=True,start_sign=-1,period_us=5000,
                     initial_left_rad=.015,initial_right_rad=-.02,epoch_boot_us=epoch,seal_boot_us=stamp(65000),
                     count=len(decisions),dropped=0,capacity=6000,write_count=len(writes),write_dropped=0,write_capacity=6064)
        raw = dict(readback=(np.array([.001,.004,.038]),np.array([[2.],[17.],[0.]])))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root/'fixture.rwlog'
            write_decision_log(path,block,decisions,writes)
            with redirect_stdout(io.StringIO()):
                converter.convert(path,root)
            meta = json.loads((root/'metadata.json').read_text())
            meta['foot_frames']=[dict(run_id=1,sequence=21,frame_us=stamp(237),frame_valid=True,timestamp_valid=True,
                                      left_valid=True,right_valid=True,left_deg=.025/diag.RAD,right_deg=-.03/diag.RAD)]
            (root/'timeseries.csv').write_text('state_id,roller_current_valid,roller_current_sample_time_us,roller_actual_current_mA\n'
                                              f'4,1,{stamp(4000)},17\n')
            stopped = diag.diagnose(root,root/'none','verified')
            self.assertEqual(stopped['observation_status'],'no measurement-state samples')
            end = stopped['controller_observation']
            self.assertEqual(end['decisions'][0][end['decision_columns'].index('first_fresh_readback_ma')],17.)
            archive = diag.step_observation(root,meta,raw,epoch)
            json.dumps(archive,allow_nan=False)
            decoded = [dict(zip(archive['decision_columns'],r)) for r in archive['decisions']]
            self.assertEqual([d['write_outcome'] for d in decoded],['driver_accepted','no_new_sequence','driver_write_failed',
                       'expired_before_write','cancelled_before_write','no_result_in_retained_writes','no_result_in_retained_writes',
                       'submission_declined','submission_declined','no_new_sequence'])
            self.assertEqual(decoded[0]['driver_accepted_ma'],target_current)
            self.assertEqual(decoded[0]['applied_ma'],-20)
            self.assertEqual(decoded[0]['first_fresh_readback_ma'],17.)
            self.assertAlmostEqual(decoded[0]['readback_after_write_ms'],1.7)
            self.assertEqual(decoded[0]['capture_us'],-1)
            self.assertEqual(decoded[0]['left_rad'],.015)
            self.assertEqual(archive['sensor_replay']['count'],8)
            self.assertEqual(archive['integer_submission_replay'],dict(compared=10,mismatched=0,guarded_zero=3,replay_unavailable=0))
            self.assertIsNone(decoded[8]['angle_rad'])
            self.assertIsNone(decoded[8]['sensor_replay_ma'])
            self.assertEqual(decoded[8]['sensor_replay_submitted_ma'],0)
            self.assertAlmostEqual(decoded[9]['sensor_replay_ma'],decoded[9]['output_ma'],places=3)
            self.assertEqual(archive['independent_camera_frame_check']['left']['matched'],1)
            self.assertEqual(archive['independent_camera_frame_check']['left']['angle_disagreement_deg']['max'],0.)
            self.assertEqual(archive['independent_camera_frame_check']['right']['matched'],0)
            self.assertEqual(archive['validity_disagreements'],0)
            self.assertEqual(sum(archive['replay_discrete_disagreements'].values()),0)
            self.assertLess(archive['sensor_replay']['max_abs_ma'],.001)
            self.assertLess(archive['work_reconstruction']['max_abs_ma'],.001)
            self.assertEqual(archive['driver_writes'][-1],list(writes[-1]))
            self.assertNotIn('decisions', diag.step_observation(root,{'diagnostic_build_id':'step_energy_frozen_v1'},raw,epoch))
            block['write_dropped']=1
            unreliable = diag.step_observation(root,{'step_energy_audit':block},raw,epoch)
            self.assertIsNone(unreliable['decisions'][0][unreliable['decision_columns'].index('first_fresh_readback_ma')])
            block['count'] += 1
            write_decision_log(path,block,decisions,writes)
            with self.assertRaisesRegex(ValueError,'count'):
                converter.convert(path,root)
            damaged = bytearray(path.read_bytes())
            damaged[-19] ^= 0x10
            path.write_bytes(damaged)
            with self.assertRaisesRegex(ValueError,'CRC'):
                converter.convert(path,root)

    def test_sensor_gap_and_exact_frame(self):
        t = np.array([.01,.02,.20])
        result = diag.interpolate(t, np.vstack([1.,2.,3.]), np.array([0.,.015,.11,.20,.21]),.025)
        np.testing.assert_allclose(result[:,0], [np.nan,1.5,np.nan,3.,np.nan],equal_nan=True)

    def test_snapshots_bound_an_unobserved_command_and_allow_uint32_rollover(self):
        raw = {'command':(np.array([0., .1,.2]), np.array([[20.,2**32-1,.08],[0.,0,.15],[40.,2,.24]]))}
        result = diag.commands(raw, np.array([-.05,.06,.099,.1,.14,.18,.2]))
        np.testing.assert_allclose(result, [np.nan,20.,20.,0.,0.,np.nan,40.],equal_nan=True)

    def test_encoder_body_relative_rate_and_reaction_work_have_consistent_signs(self):
        grid = np.arange(41)*diag.DT
        torque, passive = .009,.22
        inertia = diag.plant.gait.WHEEL_INERTIA
        acceleration = passive+1000.*diag.plant.WITH_FEET[0]*torque
        rate = acceleration*grid/diag.RAD
        rpm = (torque/inertia+acceleration)*grid/diag.RPM
        with patch.object(diag.plant.WheelHistory,'step',return_value=torque), \
                patch.object(diag.plant,'roll_acceleration',return_value=passive):
            rows = diag.balance_windows(grid,np.ones(len(grid)),rpm,np.full(len(grid),7.4),
                                        grid*0.,rate,np.zeros((len(grid),2)))
        self.assertEqual(len(rows),2)
        for row in rows:
            self.assertAlmostEqual(row['encoder_residual_rpm'],0.)
            self.assertAlmostEqual(row['roll_residual_dps'],0.)
            expected = 1000.*torque*.5*acceleration*(row['end_s']**2-row['start_s']**2)
            self.assertAlmostEqual(row['wheel_work_estimate_mj'],expected,places=4)

    def test_missing_channels_do_not_turn_into_zero_motion_or_an_observed_drive(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            (folder/'header.json').write_text(json.dumps(dict(run_start_us=1000000,run_id=1,format_version=56)))
            (folder/'metadata.json').write_text('{}')
            (folder/'timeseries.csv').write_text('state_id,t_test_ms,log_time_s\n3,0,5\n3,110,5.110\n')
            result = diag.diagnose(folder,folder/'missing.glb','fixture')
        self.assertIsNone(result['periods']['all']['roll_right_above_4deg_s'])
        self.assertIsNone(result['periods']['all']['mean_abs_applied_ma'])
        self.assertEqual(result['periods']['all']['windows_with_unresolved_command'],1)
        self.assertEqual(result['floor_observation']['status'],'unobserved')
        self.assertEqual(result['controller_observation']['recorded_decisions'],'unavailable')


if __name__=='__main__':
    unittest.main()
