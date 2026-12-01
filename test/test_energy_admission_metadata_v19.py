"""Real v19 JSON/CSV with support admission and motion-only guard diagnostics.

The same C++ fixture is compiled as v18 and v19 to check that adding admission
metadata does not relabel local aid fulfillment as next-peak energy or change
the model's J/width values. Synthetic monitor state verifies serialization,
not physical fore-aft limits, delivery, or walking recovery.
"""
from pathlib import Path
import csv
import subprocess
import tempfile
import zlib

from _project import ROOT
import convert_rwlog_to_csv as converter
from fixtures.energy.metadata import build_metadata_fixture, logger, parse
from fixtures.runtime_rwlog import write_fixture

fixture = build_metadata_fixture()
fixture = '#include "control_trials/tilt_priority.h"\n' + fixture
fixture = '#include "walking/required_work.h"\n#if WALKING_RIGHT_ARRIVAL\n#include "walking/transfer_speed.h"\n#endif\n' + fixture
fixture = fixture.replace('for(unsigned branch:{0u,15u,19u,20u,21u,22u,23u})',
                          'for(unsigned branch:{0u,15u,19u,20u,21u,22u,23u,24u})')
fixture = '#include "export_protocol.h"\n#include "foot_fast_policy.h"\n#if WALKING_RETURN_HISTORY\n#include "walking/coast_motion.h"\n#endif\n' + fixture
marker = 'class ExperimentRunner {public:\n'
assert fixture.count(marker) == 1
fixture = fixture.replace(marker, marker + r'''
  bool event_profile=false;
  bool isEventEnergyProfile() const { return event_profile; }
#if WALKING_SMALL_STEP_AB
  bool baseline=false;
  bool smallStepBaselineSelected() const { return baseline; }
#if WALKING_RETURN_HISTORY
  bool history_trial=false;
  bool passage=false;
  bool post_aid=false;
  bool prediction_trial=false;
  bool transfer_carry=false;
  bool transfer_recheck=false;
  bool isLeftTransferCarryProfile() const { return transfer_carry; }
  bool isTransferPriorityProfile() const { return transfer_carry; }
  bool isRecoveryWalkingProfile() const { return event_profile || transfer_carry; }
  bool isTransferRecheckProfile() const { return transfer_recheck; }
  bool isContinuationPriorityProfile() const { return transfer_carry; }
  bool returnPredictionTrialSelected() const { return prediction_trial || transfer_carry; }
  bool carryHistoryTrialSelected() const { return returnPredictionTrialSelected() || history_trial; }
#endif
#endif
#if defined(WALKING_ADMISSION_V19) && WALKING_ADMISSION_V19
  fore_aft_motion_guard::Guard walking_fore_aft_guard_;
  fore_aft_motion_guard::Result walking_fore_aft_last_;
  uint32_t walking_fore_aft_candidates_=0;
#endif
''')
marker = 'a.optional=i==4;a.early_budget_checked=i==4;a.early_budget_admitted=false;'
assert fixture.count(marker) == 1
fixture = fixture.replace(marker, marker + r'''
#if WALKING_RIGHT_ARRIVAL
    if(i==0){
      a.right_arrival_checked=true;a.right_base_ms=54;a.right_base_q=10.f;
      a.right_arrival=right_arrival_energy::limit(geometry,table,25.5f,3.86f,4.5f,0.f,345.f,54);
      a.right_final_j=a.right_arrival.selected_j;
    }
#endif
#if defined(WALKING_ADMISSION_V19) && WALKING_ADMISSION_V19
    const auto scope=a.return_event?energy_admission_v19::Scope::ExplicitReturnAid:
        a.optional?energy_admission_v19::Scope::OptionalMain:energy_admission_v19::Scope::OrdinaryZero;
    const auto admission=energy_admission_v19::assess(scope,decision);
    a.energy_admission_checked=true;a.energy_admission_applies=admission.applies;a.energy_admission_allowed=admission.allowed;
    a.energy_unsupported_mask=admission.unsupported_mask;a.energy_admission_reason=static_cast<uint8_t>(admission.reason);
    a.fore_aft_allowed=i!=4;a.fore_aft_reason=static_cast<uint8_t>(i==4?fore_aft_motion_guard::Reason::Candidate:fore_aft_motion_guard::Reason::Healthy);
    a.fore_aft_angle_deg=i==4?7.5f:.25f;a.fore_aft_rate_dps=i==4?35.f:1.f;
#if SUPPORT_TRANSFER_CARRY2
    if(a.return_event){
      a.arc_aid.reason=receiving_arc_aid::Reason::Applied;a.arc_aid.extra_j=.00004f;
#if SUPPORT_TRANSFER_STALL_V3
      a.arc_aid.extension_pivot_only=true;
#endif
      a.arc_foot_source=2;a.base_aid_ms=28;a.arc_candidate_ms=33;a.main_reserve_ms=50;
#if SUPPORT_TRANSFER_ARC_FEEDBACK
      a.arc_feedback_peak_ms=1250;a.arc_feedback_base_ms=30;
      a.arc_feedback_available_j=.000013f;a.arc_feedback_added_j=.000013f;
#endif
#if WALKING_RETURN_HISTORY
      a.history.first_peak_ms=2519;a.history.second_peak_ms=4242;a.history.limit_ms=28;
      a.history.deceleration=77.21f;a.history.request_j=.000044794f;
      a.history_base_ms=19;a.history_final_ms=24;
      a.history_state.body_deg=4.8134f;a.history_state.left_deg=3.66559f;a.history_state.right_deg=-.10185f;
      if (runner.prediction_trial) {
        a.return_evidence=6;a.predicted_transfer_ms=28.75f;a.predicted_terminal_deg=-1.91f;
        a.crossing_work={3132,3309,25.25f,.000079f,28,31};
      }
      if (runner.post_aid) {
        a.return_evidence=8;a.post_cap_ms=38;a.post_release_deceleration_dps2=172.43f;
        a.post_response_window_ms=21.5f;
        a.post_increment_j=.000051f;a.post_elapsed_increment_j=.000049f;
      } else if (runner.passage) {
        a.return_evidence=1;
        a.crossing_work={1351,1512,19.134f,.00003209f,11,21};
        a.crossing_work.passage_main_ms=40;
        a.crossing_work.passage_reserve_ms=54;
        a.crossing_work.passage_main_j=.00012f;
        a.crossing_work.passage_zero_dps=17.03f;
      } else if (runner.transfer_carry) {
        a.return_evidence=1;
        a.crossing_work={3168,3321,31.3949f,.000079f,15,32};
        a.crossing_work.transfer_ms=39.f;
        a.crossing_work.terminal_deg=-1.91f;
        a.crossing_work.arc_request_j=.000036f;
        a.arc_priority.base_ms=2;a.arc_priority.cap_ms=30;
        a.arc_priority.base_work_j=.00000018f;a.arc_priority.zero_work_j=.00000936f;
      }
#endif
    }
#endif
#if WALKING_TURN_OBSERVER
    if(i==0 || i==4){
      a.turn_cycle_end_ms=900;a.turn_base_ms=66;a.turn_candidate_ms=63;
      a.turn_adjustment_j=-.0000197f;
    }
#if WALKING_EVENT_ENERGY
    if(i==3) {
      a.excursion_target_deg=1.4f;a.excursion_measured_deg=.64f;a.excursion_body_deg=4.72f;
      a.excursion_base_ms=23;a.excursion_base_j=.000105f;
      a.excursion_choice=2;a.excursion_ceiling_ms=33;a.excursion_left_ms=1500;a.excursion_left_deg=.64f;
      a.excursion_left_peak_deg=3.3f;a.excursion_left_lower_deg=.78f;a.excursion_request_j=.000149f;a.excursion_available_j=.000152f;
      a.left_peak_base_j=.00028f;
      a.right_transfer_state_j=41.e-6f;a.right_transfer_cut_j=12.e-6f;a.right_transfer_cut_ms=3;
      a.foot_target_deg=2.9f;a.foot_measure_ms=600;a.foot_measured_deg=3.5f;a.foot_apex_deg=6.2f;
      a.foot_predicted_deg=3.5f;a.foot_requested_j=-18.36e-6f;
      a.foot_base_ms=68;a.foot_final_ms=65;a.foot_applied_j=-16.e-6f;
      a.phase_base_ms=78;a.phase_arrival_j=.000849f;a.phase_work_cut_j=.00004904f;
    }
    if(i==4) {
      a.yaw_cycle.cycle_deg=5.f;a.yaw_cycle.previous_deg=4.f;a.yaw_cycle.swing_deg=3.8f;
      a.yaw_room_j=15.e-6f;a.yaw_requested_j=-15.e-6f;a.yaw_applied_j=-14.e-6f;
    }
#endif
#endif
#endif
''')
marker = '  PsramString json;'
assert fixture.count(marker) == 1
fixture = fixture.replace(marker, r'''
#if WALKING_RETURN_HISTORY
  // A continuation and an ordinary aid coexist in the same sealed run. Both
  // row orders must share one compact table schema, including after a retry.
  if(argc==3) {
    const bool first_continues=std::string(argv[1])=="mixed-first";
    CHECK(first_continues || std::string(argv[1])=="mixed-last");
    auto& first=runner.walking_energy_audit_[1];
    auto& second=runner.walking_energy_audit_[2];
    second=first;
    auto& continuation=first_continues?first:second;
#if WALKING_EVENT_ENERGY && WALKING_TURN_OBSERVER
    continuation.left_release_floor_j=61.e-6f;continuation.observed_inward_cap_ms=45;
    continuation.previous_aid_width_ms=19;
#endif
    continuation.return_evidence=8;
    continuation.post_release_deceleration_dps2=172.43f;
    continuation.post_response_window_ms=21.5f;
    const std::string prefix(std::stoul(argv[2]),'x');
    PsramString out;
    host_psram_failure=true;
    CHECK(!out.reserve(foot_fast_policy::kMetadataReserveBytes) && !out.ok());
    CHECK(std::string(out.failureReason())=="reserve");
    host_psram_failure=false;
    out.clear();
    CHECK(out.reserve(foot_fast_policy::kMetadataReserveBytes));
    CHECK(!out.failureReason());
    PsramString small;
    CHECK(!small.unusedTail(1,1));
    CHECK(small.reserve(7));
    small+="abc";
    auto* tail=static_cast<char*>(small.unusedTail(4,1));
    CHECK(tail==small.c_str()+4 && !small.unusedTail(5,1));
    CHECK(!small.unusedTail(1,3) && !small.unusedTail(0,1));
    memset(tail,'x',4);
    CHECK(small.length()==3 && !strcmp(small.c_str(),"abc"));
    small+="1234";
    CHECK(!small.unusedTail(1,1) && !strcmp(small.c_str(),"abc1234"));
    small.clear();
    small.append("12345678",8);
    small.fail("walking_arc_row");
    CHECK(!small.ok() && small.length()==0 && std::string(small.failureReason())=="capacity");
    CHECK(!small.unusedTail(1,1));
    host_psram_failure=true;  // only the preallocated export buffer is available
    for (unsigned attempt=0; attempt<2; ++attempt) {
      out.clear();
      out+="{\"prefix\":\"";out.append(prefix.c_str(),prefix.size());out+="\"";
      runner.appendWalkingEnergyMetadata(out);out+="}";
      if (!out.ok()) {
        std::cerr<<"metadata_build_failed_at_"<<out.length()<<"_bytes\n";
        return 2;
      }
      const auto crc=export_protocol::crc32(0,reinterpret_cast<const uint8_t*>(out.c_str()),out.length());
      if (auto* scratch=out.unusedTail(64,16)) {
        CHECK(reinterpret_cast<uintptr_t>(scratch)%16==0);
        memset(scratch,0xa5,64);
        CHECK(strlen(out.c_str())==out.length());
        CHECK(crc==export_protocol::crc32(0,reinterpret_cast<const uint8_t*>(out.c_str()),out.length()));
      }
      std::cout<<crc<<'\n';
      std::cout.write(out.c_str(),out.length())<<'\n';
    }
    return 0;
  }
#endif
#if defined(WALKING_ADMISSION_V19) && WALKING_ADMISSION_V19
  if(!empty){
    auto& motion=runner.walking_fore_aft_last_;
    motion.valid=motion.initialized=motion.reference_ready=true;motion.allow_output=false;motion.stop=true;
    motion.start_sample_us=1000000;motion.start_roll_deg=4.f;motion.sample_us=1260000;
    motion.angle_deg=8.5f;motion.rate_dps=35.f;motion.time_to_boundary_ms=328.5f;motion.candidate_us=40000;
    motion.reason=fore_aft_motion_guard::Reason::Diverging;runner.walking_fore_aft_candidates_=3;
  }
#endif
''' + marker)

flags = ['-DEARLY_ENERGY_MAIN=1', '-DPULSE_LIFECYCLE_FIX=1', '-DWALKING_RETURN_ENERGY=1', '-DWALKING_TRANSFER_V18=1']
fixture = '#include "control_setup/run_settings.h"\n' + fixture
fixture = fixture.replace('const bool small_step=false;', '''
#if WALKING_SMALL_STEP_AB
  runner.baseline=argc>1 && std::string(argv[1])=="small-step";
#if WALKING_RETURN_HISTORY
  runner.history_trial=argc>1 && std::string(argv[1])=="history";
  runner.passage=argc>1 && std::string(argv[1])=="passage";
  runner.post_aid=argc>1 && (std::string(argv[1])=="post-aid" || std::string(argv[1])=="post-aid-v6");
  runner.prediction_trial=argc>1 && std::string(argv[1])=="prediction";
  runner.transfer_carry=!runner.baseline && !runner.history_trial && !runner.prediction_trial;
  runner.transfer_recheck=runner.transfer_carry && !(argc>1 && std::string(argv[1])=="post-aid-v6");
#if WALKING_EVENT_ENERGY
  runner.event_profile=runner.transfer_recheck;
  if (runner.event_profile) runner.transfer_carry=runner.transfer_recheck=false;
#endif
#endif
#endif
  const bool small_step=argc>1 && std::string(argv[1])=="small-step";''')
fixture = fixture.replace('const bool return_energy_mode=true;', 'const bool return_energy_mode=!small_step;')
fixture = fixture.replace('early_energy_mode=EARLY_ENERGY_MAIN;', 'early_energy_mode=EARLY_ENERGY_MAIN && !small_step;')
profile_line = next(line for line in logger.splitlines() if 'String(walking_trial::name(walking_profile_))' in line)
profile_flags = logger.split('  const bool event_energy =', 1)[1].split('#if WALKING_SMALL_STEP_AB', 1)[0]
fixture = fixture.replace('json+="{";', 'json+="{";\n#if WALKING_SMALL_STEP_AB\n'
                          '  auto walking_profile_=small_step ? walking_trial::Profile::SmallStep : walking_trial::forRun(true,8.f,0.f);\n'
                          '#if WALKING_RETURN_HISTORY\n  if(runner.history_trial) walking_profile_=walking_trial::Profile::CarryHistory;\n#endif\n'
                          '#if WALKING_RETURN_HISTORY\n  if(runner.prediction_trial) walking_profile_=walking_trial::Profile::ReturnPrediction;\n#endif\n'
                          '  if(argc>1 && std::string(argv[1])=="post-aid-v6") walking_profile_=walking_trial::Profile::LeftTransferCarryV6;\n'
                          + profile_line + '\n#endif\n'
                          '#if WALKING_SMALL_STEP_AB\n  const bool event_energy =' + profile_flags +
                          '#else\n  const bool post_aid_recheck=false, continuation_recheck=false, recovery_walk=false, transfer_recheck=false, event_energy=false;\n#endif\n')
with tempfile.TemporaryDirectory(prefix='admission_metadata_v19_') as folder:
    temp = Path(folder)
    (temp / 'test.cpp').write_text(fixture, encoding='utf8')
    previous_rows = {}
    for admission, carry, turn, arrival, event in [(False,False,False,False,False), (True,False,False,False,False),
                                                  (True,True,False,False,False), (True,True,True,False,False),
                                                  (True,True,True,True,False), (True,True,True,True,True)]:
        exe = temp / ('v19.exe' if admission else 'v18.exe')
        subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror'] + flags +
                       ['-DWALKING_ADMISSION_V19=' + str(int(admission)), '-DSUPPORT_TRANSFER_CARRY2=' + str(int(carry)),
                        '-DWALKING_TURN_OBSERVER=' + str(int(turn)), '-DSUPPORT_TRANSFER_ARC_FEEDBACK=' + str(int(turn)),
                        '-DSUPPORT_TRANSFER_STALL_V3=' + str(int(turn)),
                        '-DWALKING_SMALL_STEP_AB=' + str(int(turn)),
                        '-DWALKING_RIGHT_ARRIVAL=' + str(int(arrival)), '-DWALKING_EVENT_ENERGY=' + str(int(event)),
                        '-DSUPPORT_TRANSFER_V39=' + str(int(arrival)),
                        '-DFOOT_LOW_LATENCY_V20=' + str(int(arrival)),
                        '-DFOOT_STABLE40_V36=' + str(int(arrival)),
                        '-DWALKING_RETURN_HISTORY=' + str(int(arrival)), '-DWALKING_RECOVERY_V6=' + str(int(arrival)),
                        '-I' + str(ROOT / 'test/fixtures/arduino'),
                        '-I' + str(ROOT / 'src'), str(temp / 'test.cpp'), '-o', str(exe)], check=True)
        if event:
            # Exercise walk8 at comparable PSRAM occupancy to a large recorded run.
            first_crc, first, retry_crc, retry = subprocess.check_output(
                [str(exe), 'mixed-first', '954133']).splitlines()
            assert first == retry and int(first_crc) == int(retry_crc) == zlib.crc32(retry)
            packed = parse(retry)
            assert packed['walking_energy']['control_math_revision'] == 20
            assert packed['walking_energy']['common_sway_target_ceiling_deg'] == 5.5
            assert packed['walking_energy']['below_fit_first_aid_loss'] == 'observed_to_zero_minimum_of_first_and_observed_beyond_zero'
            assert packed['walking_energy']['left_swing_zero_width_limit'] == 'minimum_of_wheel_time_and_supported_charge'
            budget = packed['walking_energy']
            assert abs(budget['foot_work_gain_J_per_deg'] - 30.6e-6) < 1e-9
            assert abs(budget['aligned_left_placement_gain_J_per_deg']-.25/2081.887)<1e-9
            assert abs(budget['left_peak_work_gain']-.5788042)<1e-6
            assert budget['right_transfer_fraction']==.25 and budget['right_transfer_reference_deg']==7
            assert budget['early_left_loss_domain']==dict(distance_deg=[1.45,6.15],speed_dps=[20.75,30.6],
                                                          reach_difference_deg=[1,8])
            assert 'next_half_degree_only' in budget['early_left_loss_gate']
            swing=budget['swing_excursion']
            assert swing['target_L_R_deg']==[1.4,3.6] and swing['entry_uJ_per_dps2_L_R']==[0,.11]
            assert swing['peak_energy_per_work_L_R']==[.5788042,1.0961082] and swing['min_stage_deg']==5.5
            assert swing['right_trim_left_windows']=='previous_complete_and_just_ended_received_lower_bound'
            assert abs(budget['left_peak_placement_gain_J_per_deg']-1/2081.887)<1e-9
            assert abs(budget['aligned_left_work_max_J']-382e-6)<1e-9 and budget['aligned_left_arrival_limit']=='current_stage_target'
            assert abs(budget['yaw_work_gain_J_per_deg'] - 6e-6) < 1e-9 and abs(budget['yaw_work_fraction']-.1) < 1e-8
            assert (budget['yaw_deadband_deg'],budget['yaw_arrival_floor_deg']) == (1.5,6.5)
            assert abs(budget['right_swing_peak_energy_gain'] - 1.0961082) < 1e-6
            assert (budget['foot_target_left_deg'],budget['foot_target_right_deg']) == (1.,2.9)
            assert (budget['base_half_cycle_ms'], budget['single_pulse_max_ms'],
                    budget['left_swing_zero_max_credit_ms'], budget['combined_half_cycle_envelope_ms'],
                    budget['consecutive_pair_budget_ms'],budget['body_only_credit_ms']) == (80, 80, 79, 159, 160, 20)
            assert packed['walking_energy']['cad_hinge_deg_per_forward_camera_deg'] == -1
            rwlog = temp / 'event_energy_v1.rwlog'
            write_fixture(rwlog, packed)
            data = rwlog.read_bytes()
            assert converter.verify_crc(data, converter.parse_header(data))
            decoded = temp / 'walk8'
            converter.convert(rwlog, decoded)
            with (decoded / 'walking_energy.csv').open(newline='', encoding='utf8') as stream:
                exported = list(csv.DictReader(stream))
            assert len(exported) == 7 and exported[0]['arc_approach_cap_ms'] == ''
            assert float(exported[1]['arc_response_window_ms']) == 21.5
            assert exported[1]['arc_main_reserve_ms'] == '50'
            assert exported[1]['arc_observed_inward_cap_ms'] == '45'
            assert exported[1]['arc_legacy_guarded_ms']=='19'
            assert abs(float(exported[1]['arc_left_release_floor_j'])-61.e-6)<1.e-9
            assert abs(float(exported[1]['arc_post_release_decel_dps2'])-172.43) < 1.e-4
            assert exported[0]['right_phase_arrival_j'] == ''
            assert exported[0]['left_peak_base_j'] == ''
            assert abs(float(exported[3]['left_peak_base_j'])-.00028)<1e-9
            assert float(exported[0]['right_transfer_state_j']) == 0
            assert abs(float(exported[3]['right_transfer_state_j']) - 41.e-6) < 1.e-9
            issued_transfer = exported[3]['executed'].lower() in ('true','1')
            assert abs(float(exported[3]['right_transfer_cut_j']) - (12.e-6 if issued_transfer else 0)) < 1.e-9
            assert int(exported[3]['right_transfer_cut_ms']) == (3 if issued_transfer else 0)
            assert exported[3]['right_phase_base_ms'] == '78'
            assert exported[3]['foot_measure_ms'] == '600' and float(exported[3]['foot_predicted_deg']) == 3.5
            assert exported[0]['excursion_target_deg']=='' and exported[3]['excursion_base_ms']=='23'
            assert (exported[3]['excursion_ceiling_ms'],exported[3]['excursion_choice'],exported[3]['excursion_left_ms'])==('33','2','1500')
            assert all(abs(float(exported[3][k])-v)<1.e-6 for k,v in [
                ('excursion_target_deg',1.4),('excursion_measured_deg',.64),('excursion_body_ref_deg',4.72),
                ('excursion_base_j',.000105),('excursion_left_body_deg',3.3),('excursion_left_deg',.64),('excursion_left_lower_deg',.78),
                ('excursion_request_j',.000149),('excursion_existing_j',.000152)])
            assert abs(float(exported[3]['foot_requested_j'])+18.36e-6) < 1.e-9
            assert (exported[3]['foot_base_ms'],exported[3]['foot_final_ms']) == ('68','65')
            assert abs(float(exported[3]['foot_guarded_j'])+16.e-6) < 1.e-9
            issued = -16.e-6 if exported[3]['executed'].lower() in ('true','1') else 0.
            assert abs(float(exported[3]['foot_commanded_j'])-issued) < 1.e-9
            assert exported[3]['yaw_cycle_deg'] == ''
            assert all(abs(float(exported[4][k])-v)<1e-6 for k,v in
                       [('yaw_cycle_deg',5),('yaw_previous_deg',4),('yaw_swing_deg',3.8)])
            for k, value in [('yaw_room_j',15e-6),('yaw_requested_j',-15e-6),('yaw_guarded_j',-14e-6)]:
                assert abs(float(exported[4][k])-value) < 1e-9
            yaw_issued = -14e-6 if exported[4]['executed'].lower() in ('true','1') else 0.
            assert abs(float(exported[4]['yaw_commanded_j'])-yaw_issued) < 1e-9
            assert abs(float(exported[3]['right_phase_arrival_j'])-.000849) < 1.e-9
            assert abs(float(exported[3]['right_phase_work_cut_j'])-.00004904) < 1.e-9
            assert exported[4]['right_phase_arrival_j'] == ''
            print(f'walk8: sealed {len(retry)} bytes, retry identical, RWLOG CRC and arc CSV fields verified')
            # Exercise the current model's production RWLOG serializer at both empty and nonempty counts.
            for mode, expected in [('', 7), ('empty', 0)]:
                payload = subprocess.check_output([str(exe)] + ([mode] if mode else []))
                raw, _ = map(parse, payload.splitlines())
                model = raw['walking_energy']
                assert raw['walking_profile'] == 'event_energy_v1'
                assert model['control_math_revision'] == 20 and model['total'] == expected
                assert raw['energy_model'] == raw['wheel_work_model_revision'] == model['selector_revision'] == 'event_energy_v1'
                assert raw['early_energy_main']['active'] is False
                assert all(e['free_model_revision'] == 'event_energy_v1' for e in raw['event_revision_checks'] if e['branch'] == 24)
                assert 'bidirectional_receiving_arc' in raw['foot_timing']['policy']
                assert model['post_aid_policy'] == 'both_sides_once_two_fresh_decelerations_insufficient_carry_at_zero'
                assert raw['energy_admission']['fresh_foot_return_aid']
                assert 'kappa*abs(omega_rad)*Q_As' in raw['lateral_energy_formula']
                assert 'fixed_coast_plus_rate_charge' in raw['energy_control_autonomous_free_model']
                expanded = converter.expand_tables(raw)['walking_energy']
                assert len(expanded['records']) == expected
                for aid in expanded['arc_aids']:
                    assert set(aid) == {'row_index', 'arc_main_reserve_ms', 'arc_approach_cap_ms', 'arc_response_window_ms',
                                        'arc_predicted_transfer_ms', 'arc_predicted_terminal_deg', 'arc_post_increment_j',
                                        'arc_post_elapsed_increment_j', 'arc_post_release_decel_dps2',
                                        'arc_left_release_floor_j','arc_observed_inward_cap_ms','arc_legacy_guarded_ms'}
            continue
        if arrival:
            # Prior firmware failed at exactly byte 967452 with these synthetic
            # prefixes. Their size represents preceding sensor metadata.
            for mode, continuation_index, prefix_size in [('mixed-first', 1, 954133),
                                                          ('mixed-last', 2, 954177)]:
                first_crc, original, retry_crc, payload = subprocess.check_output(
                    [str(exe), mode, str(prefix_size)]).splitlines()
                assert original == payload and len(payload) > 967452
                assert int(first_crc) == int(retry_crc) == zlib.crc32(payload)
                raw = parse(payload)
                assert raw['prefix'] == 'x' * prefix_size
                metadata = converter.expand_tables(raw)
                block = metadata['walking_energy']
                assert block['stored'] == block['total'] == 7 and not block['truncated']
                assert [aid['row_index'] for aid in block['arc_aids']] == [1, 2]
                for aid in block['arc_aids']:
                    index = aid['row_index']
                    expected = index == continuation_index
                    assert block['records'][index]['return_evidence'] == (8 if expected else 1)
                    value = aid['arc_post_release_decel_dps2']
                    if expected:
                        assert abs(value - 172.43) < 1.e-4
                        assert aid['arc_post_response_window_ms'] == 21.5
                    else:
                        assert value is None
                        assert aid['arc_post_response_window_ms'] is None
                output_dir = temp / mode
                rwlog = temp / (mode + '.rwlog')
                write_fixture(rwlog, raw)
                binary = rwlog.read_bytes()
                assert converter.verify_crc(binary, converter.parse_header(binary))
                converter.convert(rwlog, output_dir)
                with (output_dir/'walking_energy.csv').open(newline='', encoding='utf8') as stream:
                    rows = list(csv.DictReader(stream))
                assert abs(float(rows[continuation_index]['arc_post_release_decel_dps2']) - 172.43) < 1.e-4
                assert rows[3-continuation_index]['arc_post_release_decel_dps2'] == ''
                assert float(rows[continuation_index]['arc_post_response_window_ms']) == 21.5
                assert rows[3-continuation_index]['arc_post_response_window_ms'] == ''
                print(f'{mode}: sealed metadata {len(payload)} bytes, CRC {int(retry_crc):08x}, '
                      'identical on retry, combined RWLOG and CSV verified')
        modes = [('', 7), ('empty', 0)] + ([('small-step', 7)] if turn else []) + ([('history', 7),('prediction', 7),('passage', 7),('post-aid', 7),('post-aid-v6', 7)] if arrival else [])
        for mode, count in modes:
            output = subprocess.check_output([str(exe)] + ([mode] if mode else []), text=True).splitlines()
            raw, _ = map(parse, output)
            metadata = converter.expand_tables(raw)
            rows = metadata['walking_energy']['records']
            if turn:
                assert raw['walking_profile'] == ('v14_small_step' if mode=='small-step' else
                                                  'left_return_history_v1' if mode=='history' else
                                                  'left_return_prediction_v1' if mode=='prediction' else
                                                  'left_transfer_carry_v6' if mode=='post-aid-v6' else
                                                  'left_transfer_carry_v7' if arrival else 'turn3')
            if arrival and mode!='small-step':
                model=metadata['walking_energy']
                assert model['right_arrival_model']==('positive_unassisted_real_zero_startup_4p5_5_v1'
                       if raw['walking_profile'] in ('left_transfer_carry_v6', 'left_transfer_carry_v7') else 'positive_unassisted_real_zero_startup_4p5_v1')
                if rows:
                    r=rows[0]
                    assert r['right_arrival_checked'] and r['right_arrival_eligible']
                    assert model['right_arrival_reason_names'][r['right_arrival_reason']]=='reduced'
                    assert r['right_arrival_base_ms']==54 and 0<r['right_arrival_limit_ms']<54
                    assert r['right_arrival_base_j']>r['right_arrival_final_j']
                    assert not rows[1]['right_arrival_checked'] and rows[1]['right_arrival_final_j'] is None
            else:
                assert 'right_arrival_model' not in metadata['walking_energy']
            if mode=='small-step':
                revision = 'walking_peak_rate_energy_v14'
                assert all(raw[key]==revision for key in ('energy_model','wheel_work_model_revision','lateral_energy_revision',
                                                          'energy_control_autonomous_revision','energy_request_audit_revision'))
                assert raw['foot_timing']['active'] is False and raw['walking_transfer']['active'] is False
                assert raw['fore_aft_motion_guard']['active'] and raw['energy_admission']['early_cap_ms']==15
                assert raw['energy_admission']['reason_names'][9]=='no_positive_small_step_work'
                assert 'v14_nearest_energy_error' in raw['energy_control_autonomous_policy']
                assert revision in raw['energy_control_autonomous_free_model']
                block=metadata['walking_energy']
                assert block['revision']=='small_step_v14_current_guards' and block['selector_revision']==revision
                assert block['branch']==19 and block['generic_early_15ms_cap_active'] is True
                assert block['completion_revision']=='actual_elapsed_pulse_completion_v16'
                assert block['foot_role']=='observation_only'
                continue
            if not admission:
                assert raw['energy_model'] == 'walking_energy_transfer_v18'
                assert 'energy_admission' not in raw and 'fore_aft_motion_guard' not in raw
                previous_rows[mode] = rows
                continue
            revision = 'walking_energy_admission_v19'
            for key in ['energy_model', 'wheel_work_model_revision', 'lateral_energy_revision',
                        'energy_control_autonomous_revision', 'energy_request_audit_revision']:
                assert raw[key] == revision, (key, raw[key])
            assert raw['work_control_branch_codes']['23'] == 'walking_energy_transfer_v18'
            assert raw['work_control_branch_codes']['24'] == revision
            assert raw['walking_transfer']['revision'] == revision and raw['walking_transfer']['branch'] == 24
            assert raw['walking_transfer']['combined_halfcycle_ceiling_ms'] == 80
            assert raw['walking_transfer']['assisted_halfcycle_used_for_arrival_bias_learning'] is False
            assert 'v19_optional_main' in raw['energy_control_autonomous_policy']
            assert 'walking_energy_admission_v19:' in raw['energy_control_autonomous_free_model']
            gate = raw['energy_admission']
            for key in ['active', 'optional_only', 'passive_rate_support_required', 'work_rate_support_required',
                        'charge_support_required', 'ordinary_zero_and_aid_exempt', 'negative_no_joint_support']:
                assert gate[key] is True, key
            for key in ['request_j_changed', 'selected_width_changed', 'selected_current_changed', 'rejected_optional_consumes_ZERO']:
                assert gate[key] is False, key
            assert gate['unsupported_mask_bits'] == {'1': 'passive_rate', '2': 'work_rate', '4': 'charge'}
            assert gate['reason_names'][1:3] == ['ordinary_zero_exempt', 'explicit_return_aid_exempt']
            assert 'not_joint_validation' in gate['coverage_semantics']
            guard = raw['fore_aft_motion_guard']
            assert guard['revision'] == 'fore_aft_motion_guard_v19'
            for key in ['physical_limit_identified', 'inertia_identified', 'energy_model_identified',
                        'corrective_work_commanded', 'fall_prevention_guaranteed', 'few_degree_static_pose_rejected']:
                assert guard[key] is False, key
            assert 'provisional_motion_envelope' in guard['interpretation']
            block = raw['walking_energy']
            if carry:
                aids = metadata['walking_energy']['arc_aids']
                assert len(aids) == bool(count)
                assert 'arc_aid_reason' not in block['records']['fields']
                if count:
                    assert aids[0]['row_index'] == 1 and aids[0]['arc_foot_source'] == 2
                    if raw.get('walking_profile') not in ('left_transfer_carry_v6', 'left_transfer_carry_v7'):
                        assert 'arc_post_release_decel_dps2' not in aids[0]
                    assert block['arc_aid_reason_names'][aids[0]['arc_aid_reason']] == 'applied'
                    assert block['arc_aid_reason_names'][10] == 'command_veto'
                    if turn:
                        assert block['return_evidence_names'][5] == 'measured_arc_shortfall'
                        assert aids[0]['arc_extension_pivot_only'] is True
                        assert aids[0]['arc_feedback_peak_ms']==1250 and aids[0]['arc_feedback_base_ms']==30
                        assert abs(aids[0]['arc_feedback_available_j']-.000013)<1.e-10
                        assert aids[0]['arc_feedback_command_j']==(aids[0]['arc_feedback_available_j'] if block['records']['rows'][1][block['records']['fields'].index('executed')] else 0)
            else:
                assert 'arc_aids' not in block
            assert block['revision'] == block['selector_revision'] == revision and block['branch'] == 24
            assert block['control_math_revision'] == 2
            assert block['combined_half_cycle_envelope_ms'] == 80 and block['main_at_real_zero_after_aid'] is True
            assert block['completion_reason_names'][5] == 'mechanical_zero_cutoff'
            assert 'not_next_peak' in block['aid_prediction_semantics']
            assert block['stored'] == block['total'] == count and block['truncated'] is False
            detail = block['fore_aft_motion_guard']
            assert detail['motion_only_not_J'] is True and detail['physical_stability_limit_identified'] is False
            expected = {'candidate_angle_deg': 6, 'minimum_outward_rate_dps': 20, 'predicted_boundary_deg': 20,
                        'maximum_time_to_boundary_ms': 350, 'confirmation_us': 40000,
                        'minimum_outward_gain_deg': 1, 'maximum_sample_age_us': 10000}
            for key, value in expected.items():
                assert detail[key] == value, (key, detail[key])
            for event in raw['event_revision_checks']:
                if event['branch'] == 24:
                    assert event['free_model_revision'] == event['arrival_energy_model_revision'] == revision
                    assert event['maximum_input_work_j'] > 0
                if event['branch'] == 23:
                    assert event['arrival_energy_model_revision'] == 'walking_energy_transfer_v18'
            fields = raw['walking_energy']['records']['fields']
            assert len(fields) == len(set(fields))
            assert all(len(row) == len(fields) for row in raw['walking_energy']['records']['rows'])
            for prior, current in zip(previous_rows['' if mode in ('history','prediction','passage','post-aid','post-aid-v6') else mode], rows):
                for key in ['available_j', 'target_j', 'potential_j', 'request_j', 'predicted_work_j',
                            'predicted_arrival_j', 'unmet_j', 'q_mas', 'requested_ms', 'guarded_ms']:
                    assert current[key] == prior[key], (key, current[key], prior[key])
                expected_mask = sum(bit for bit, key in [(1, 'passive_rate_supported'), (2, 'work_rate_supported'),
                                                       (4, 'charge_supported')] if not current[key])
                assert current['energy_unsupported_mask'] == expected_mask
            out = temp / (('arrival_' if arrival else 'turn_' if turn else 'carry_' if carry else 'v19_') + (mode or 'rows'))
            out.mkdir()
            assert converter.write_walking_energy_diagnostics(metadata, out) == count
            if count:
                full, aid, _, _, optional, _, _ = rows
                assert full['energy_admission_checked'] and full['energy_admission_allowed'] and not full['energy_admission_applies']
                assert full['energy_admission_reason'] == 1
                assert aid['energy_admission_allowed'] and not aid['energy_admission_applies'] and aid['energy_admission_reason'] == 2
                assert aid['return_event'] and aid['available_j'] == 0
                assert aid['predicted_arrival_j'] == aid['predicted_work_j']
                assert optional['energy_admission_checked'] and optional['energy_admission_applies'] and not optional['energy_admission_allowed']
                assert optional['energy_admission_reason'] in [5, 6, 7, 8] and not optional['executed']
                assert optional['fore_aft_allowed'] is False and optional['fore_aft_reason'] == 3
                assert optional['fore_aft_angle_deg'] == 7.5 and optional['fore_aft_rate_dps'] == 35
                assert detail['initialized'] is True and detail['stop'] is True and detail['allow_output'] is False
                assert detail['reason'] == 'fore_aft_outward_divergence' and detail['candidate_entries'] == 3
                assert detail['start_sample_us'] == 1000000 and detail['start_roll_deg'] == 4
                assert detail['last_sample_us'] == 1260000 and detail['candidate_us'] == 40000
                assert detail['angle_deg'] == 8.5 and detail['rate_dps'] == 35
                with (out / 'walking_energy.csv').open(newline='', encoding='utf8') as stream:
                    csv_rows = list(csv.DictReader(stream))
                if arrival:
                    assert csv_rows[0]['right_arrival_base_ms']=='54'
                    assert int(csv_rows[0]['right_arrival_limit_ms'])<54
                    assert csv_rows[0]['right_arrival_eligible']=='True'
                if carry:
                    assert csv_rows[1]['arc_base_guarded_ms'] == '28' and csv_rows[1]['arc_main_reserve_ms'] == '50'
                    assert all(row['arc_aid_reason'] == '' for i, row in enumerate(csv_rows) if i != 1)
                    if arrival and mode in ('','history','prediction','passage','post-aid','post-aid-v6'):
                        assert csv_rows[1]['arc_history_base_ms']=='19' and csv_rows[1]['arc_history_selected_ms']=='24'
                        assert csv_rows[1]['arc_history_first_peak_ms']=='2519' and csv_rows[1]['arc_history_second_peak_ms']=='4242'
                        assert csv_rows[1]['arc_history_limit_ms']=='28' and float(csv_rows[1]['arc_history_request_j'])>0
                        assert all(row['arc_history_selected_ms']=='' for i,row in enumerate(csv_rows) if i!=1)
                    else:
                        assert 'arc_history_selected_ms' not in csv_rows[1]
                    if mode=='prediction':
                        assert block['return_evidence_names'][int(csv_rows[1]['return_evidence'])]=='predicted_arc_shortfall'
                        assert float(csv_rows[1]['arc_predicted_transfer_ms'])==28.75
                        assert abs(float(csv_rows[1]['arc_predicted_terminal_deg'])+1.91)<1e-5
                        assert int(csv_rows[1]['arc_crossing_ref_zero_ms'])==3132
                        assert int(csv_rows[1]['arc_crossing_selected_ms'])==31
                    if arrival and mode=='':
                        assert (int(csv_rows[1]['arc_priority_base_ms']),int(csv_rows[1]['arc_priority_cap_ms']))==(2,30)
                        assert abs(float(csv_rows[1]['arc_priority_base_j'])-.00000018)<1e-9
                        assert abs(float(csv_rows[1]['arc_priority_zero_j'])-.00000936)<1e-9
                        assert float(csv_rows[1]['arc_approach_transfer_ms'])==39
                        assert abs(float(csv_rows[1]['arc_approach_terminal_deg'])+1.91)<1e-5
                        assert abs(float(csv_rows[1]['arc_approach_request_j'])-.000036)<1e-9
                        assert int(csv_rows[1]['arc_crossing_ref_zero_ms'])==3168
                        assert int(csv_rows[1]['arc_crossing_selected_ms'])==32
                    elif arrival and mode in ('post-aid','post-aid-v6'):
                        row = csv_rows[1]
                        if mode=='post-aid-v6':
                            assert 'one_fresh_inward_recheck' in raw['foot_timing']['policy']
                            assert 'observed_carry_can_end_continuation_early' in raw['foot_timing']['policy']
                            assert 'arc_post_response_window_ms' not in row
                        else:
                            assert 'recheck_measured_deceleration_and_residual_current' in raw['foot_timing']['policy']
                            assert 'estimate_work_for_next_support_and_actual_ZERO_main' in raw['foot_timing']['policy']
                            assert float(row['arc_post_response_window_ms']) == 21.5
                        assert block['return_evidence_names'][8]=='continue_after_observed_loss'
                        assert block['completion_reason_names'][7]=='observed_carry_cutoff'
                        assert block['reversal_cutoff_scope']=='post_aid_or_priority_assist_two_fresh_outward_rates_before_zero'
                        assert abs(block['post_aid_coast_fall_tau_s']-.070)<1e-5
                        assert block['return_evidence_names'][7]=='post_aid_shortfall'
                        assert block['return_evidence_names'][int(row['return_evidence'])]=='continue_after_observed_loss'
                        assert abs(float(row['arc_post_release_decel_dps2'])-172.43)<1e-4
                        assert int(row['arc_post_cap_ms']) == 38
                        assert abs(float(row['arc_post_increment_j'])-51e-6) < 1e-9
                        assert abs(float(row['arc_post_elapsed_increment_j'])-49e-6) < 1e-9
                    elif arrival and mode=='passage':
                        row=csv_rows[1]
                        assert row['arc_approach_transfer_ms']==''
                        assert int(row['arc_crossing_ref_zero_ms'])==1351
                        assert (int(row['arc_crossing_base_ms']),int(row['arc_crossing_selected_ms']))==(11,21)
                        assert (int(row['arc_passage_main_ms']),int(row['arc_passage_reserve_ms']))==(40,54)
                        assert abs(float(row['arc_passage_main_j'])-.00012)<1e-9
                        assert abs(float(row['arc_passage_zero_dps'])-17.03)<1e-4
                    else:
                        assert 'arc_approach_transfer_ms' not in csv_rows[1]
                if turn:
                    assert csv_rows[1]['arc_extension_pivot_only'] == 'True'
                    for index in (0,4):
                        event = csv_rows[index]
                        assert event['turn_cycle_end_ms'] == '900'
                        assert event['turn_base_ms'] == '66' and event['turn_candidate_ms'] == '63'
                        assert abs(float(event['turn_adjustment_j']) + .0000197) < 1.e-9
                    assert float(csv_rows[0]['turn_command_adjustment_j']) == float(csv_rows[0]['turn_adjustment_j'])
                    assert float(csv_rows[4]['turn_command_adjustment_j']) == 0
                assert csv_rows[4]['energy_admission_applies'] == 'True'
                assert csv_rows[4]['energy_admission_allowed'] == csv_rows[4]['fore_aft_allowed'] == 'False'
                assert float(csv_rows[4]['fore_aft_angle_deg']) == 7.5
            else:
                assert detail['initialized'] is False and detail['angle_deg'] is None
    defines = ['FOOT_EARLY_TRIAL', 'ANGLE_EARLY_TRIAL', 'WALK_SMOOTH_TRIAL', 'SYMMETRIC_RESCUE_TRIAL',
               'EARLY_RESCUE_TRIAL', 'SWAY_BALANCE_TRIAL', 'FOOT_SUPPORT_ASSIST', 'FOOT_SUPPORT_LOCAL',
               'FOOT_SUPPORT_TRANSFER', 'FOOT_SUPPORT_ENERGY', 'EARLY_ENERGY_MAIN', 'PULSE_LIFECYCLE_FIX',
               'WALKING_RETURN_ENERGY', 'WALKING_TRANSFER_V18', 'WEB_PAGE_TRANSPORT_FIX', 'WALKING_AUDIT_PSRAM',
               'WALKING_ADMISSION_V19']
    macros = subprocess.check_output(['g++', '-E', '-dM', '-x', 'c++', str(ROOT / 'src/runtime_diagnostics.h')] +
                                     ['-D' + name + '=1' for name in defines], text=True)
    assert '#define RUNTIME_DIAGNOSTIC_BUILD_ID "walking-energy-admission-v19"' in macros

print('v19 real metadata: branch24/support admission/motion envelope/audit reasons/unchanged v18 J-width/CSV PASS')
