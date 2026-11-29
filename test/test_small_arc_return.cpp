#define SUPPORT_TRANSFER_V39 1
#define SUPPORT_TRANSFER_CARRY2 1
#define SUPPORT_TRANSFER_STALL_V3 1
#define WALKING_RETURN_HISTORY 1
#include "walking/coast_motion.h"
#include "walking/wheel_input.h"
#include <cassert>
#include <cmath>

using namespace return_observation_policy;

struct Fixture {
  Observer observer;
  Input in;
  periodic_foot::Packet p;

  Fixture() {
    in.active=true; in.run_id=in.foot.run_id=1; in.side=1; in.peak_ms=140; in.peak_deg=6;
    in.rate_dps=-15; in.angle_deg=1.65f; in.periodic_acceleration_dps2=75; in.fore_aft_deg=-.32f;
    in.target_j=.000343854f; in.periodic=&p;
    auto& f=in.foot;
    f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_detected=f.right_detected=f.left_range_ok=f.right_range_ok=true;
    p.epoch_us=1000000; p.left.measured=f.left_deg=2.2f; p.right.measured=f.right_deg=-.22f;
  }
  void frame(unsigned count, unsigned time_ms) {
    in.now=time_ms; in.sample_us=1000000+1000*time_ms; p.count=count;
    p.scheduled_us=in.sample_us-1000; p.published_us=in.sample_us-500;
    p.left.sequence=p.right.sequence=in.foot.sequence=count;
    p.left.image_us=p.right.image_us=in.foot.image_us=in.sample_us-35000;
    in.foot.frame_ms=time_ms-35; in.foot.ready_ms=time_ms-10;
  }
  Choice check() {return observer.observe(in);}
  void seed() {frame(12,301); assert(!check().selected);}
};

// Two archived observations before the receiving sole was lower in 195727101.
static void closingGap(Fixture& f, bool second) {
  const float left=second?2.54249f:2.77112f, right=second?-.16792f:-.19631f;
  f.frame(second?159:158,second?3977:3951);
  f.p.scheduled_us=f.p.epoch_us+(second?3975000:3950000);
  f.in.peak_ms=3739; f.in.peak_deg=6.83069f;
  f.in.angle_deg=second?3.329228f:3.649064f;
  f.in.rate_dps=second?-10.25376f:-12.96226f;
  f.in.periodic_acceleration_dps2=second?108.4528f:149.6926f;
  f.in.fore_aft_deg=second?-.5500403f:-.6988953f;
  f.p.left.measured=f.in.foot.left_deg=left;
  f.p.right.measured=f.in.foot.right_deg=right;
  assert(support_transfer_plan::supportGap(left,right,f.in.fore_aft_deg,f.in.angle_deg)>0);
}

static void testPredictedReturn() {
  Fixture forecast;
  forecast.in.predict_left_return=true; forecast.in.current_rise_tau_s=.0316522f;
  closingGap(forecast,false); assert(!forecast.check().selected);
  closingGap(forecast,true); const auto choice=forecast.check();
  assert(choice.selected && choice.evidence==Evidence::PredictedArcShortfall);
  assert(choice.predicted_transfer_ms>25 && choice.predicted_transfer_ms<31.6522f);
  assert(choice.terminal_deg<-1.8f && choice.terminal_deg>-2.f);
  assert(choice.request_j>0 && choice.request_j<=.25f*forecast.in.target_j);
  assert(!forecast.check().selected);
  const auto observe_first=[](Fixture& f) {
    f.in.predict_left_return=true; f.in.current_rise_tau_s=.0316522f;
    closingGap(f,false); assert(!f.check().selected);
  };
  Fixture baseline; closingGap(baseline,false); assert(!baseline.check().selected);
  closingGap(baseline,true); assert(!baseline.check().selected);
  Fixture received; received.in.predict_left_return=true; received.in.current_rise_tau_s=.0316522f;
  received.seed(); received.frame(13,326);
  const auto existing=received.check(); assert(existing.selected && existing.evidence==Evidence::MeasuredArcShortfall);
  assert(std::isnan(existing.predicted_transfer_ms) && std::isnan(existing.terminal_deg));
  Fixture lead; observe_first(lead); closingGap(lead,true);
  lead.in.current_rise_tau_s=.010f; assert(!lead.check().selected);
  Fixture reversed; observe_first(reversed); reversed.in.rate_dps=.5f;
  assert(!reversed.check().selected);
  closingGap(reversed,false); reversed.frame(159,3976); assert(!reversed.check().selected);
  closingGap(reversed,true); reversed.frame(160,4001); assert(!reversed.check().selected);
  Fixture coast; observe_first(coast); closingGap(coast,true);
  coast.in.periodic_acceleration_dps2=5; assert(!coast.check().selected);
  Fixture opening; observe_first(opening); closingGap(opening,true);
  opening.in.angle_deg=3.9f; assert(!opening.check().selected);
  Fixture shared; observe_first(shared); const auto image=shared.in.foot.image_us; closingGap(shared,true);
  shared.in.foot.image_us=shared.p.left.image_us=shared.p.right.image_us=image; assert(!shared.check().selected);
  Fixture consumed; observe_first(consumed); consumed.observer.consume(1,3739);
  closingGap(consumed,true); assert(!consumed.check().selected);
}

static void testEventEnergyApproach() {
  // The coast can reach mechanical zero in both cases. It cannot clear the
  // receiving inner arc at 5 deg/s. Reflect the whole motion to test polarity.
  for (int source:{-1,1}) {
    const auto sample=[&](Fixture& f,bool second,float final_speed=15.f) {
      f.frame(second?13:12,second?326:301);
      f.in.event_energy=true; f.in.current_rise_tau_s=.0316522f; f.in.side=source;
      f.in.angle_deg=source*(second?1.25f:1.65f);
      f.in.rate_dps=-source*(final_speed+(second?0.f:2.f));
      f.in.periodic_acceleration_dps2=source*80.f;
      f.p.left.measured=f.in.foot.left_deg=f.p.left.estimated=source>0?4.f:0.f;
      f.p.right.measured=f.in.foot.right_deg=f.p.right.estimated=source>0?0.f:4.f;
    };
    Fixture loss; sample(loss,false); assert(!loss.check().selected); sample(loss,true);
    const auto out=loss.check();
    assert(out.selected && out.evidence==Evidence::MeasuredArcShortfall);
    assert(out.stopping_distance_deg>1.25f && -source*out.terminal_deg>1.8f && out.loss_cap_ms==80);
    const float distance=-source*(out.terminal_deg-loss.in.angle_deg);
    const float expected=coast_motion::energyShortfall(-source,distance,15.f,5.f,80.f);
    assert(std::fabs(out.request_j-expected)<1.e-10f && out.foot_age_ms==35);
    assert(!loss.check().selected); loss.observer.consume(1,140);
    sample(loss,false); sample(loss,true); assert(!loss.check().selected);
    Fixture coast; sample(coast,false,29.f); assert(!coast.check().selected);
    sample(coast,true,29.f); assert(!coast.check().selected);
    Fixture stale; sample(stale,false); assert(!stale.check().selected); sample(stale,true);
    stale.p.left.image_us=stale.p.right.image_us=stale.in.foot.image_us=stale.in.sample_us-75001;
    assert(!stale.check().selected);
    Fixture held; sample(held,false); assert(!held.check().selected);
    const auto image=held.p.left.image_us;
    sample(held,true); held.p.left.image_us=held.p.right.image_us=held.in.foot.image_us=image;
    assert(!held.check().selected);
    Fixture missing; sample(missing,false); assert(!missing.check().selected); sample(missing,true);
    missing.in.foot.left_detected=false; assert(!missing.check().selected);
    Fixture wrong; sample(wrong,false); assert(!wrong.check().selected); sample(wrong,true);
    wrong.in.rate_dps=-wrong.in.rate_dps; assert(!wrong.check().selected);
    Fixture late; sample(late,false); late.in.periodic_acceleration_dps2=source*550.f;
    assert(!late.check().selected); sample(late,true); assert(!late.check().selected);

    // With the forward-camera/CAD mapping these two archived poses already
    // have a lower receiving sole. Shifting the body 1.4 degrees outward
    // leaves equality just ahead; reflect both cases for the right foot.
    for (bool further_out:{false,true}) {
      Fixture early; early.in.event_energy=true; early.in.current_rise_tau_s=.0316522f;
      for (bool second:{false,true}) {
        closingGap(early,second);
        if (source<0) {
          std::swap(early.p.left.measured,early.p.right.measured);
          std::swap(early.in.foot.left_deg,early.in.foot.right_deg);
          early.in.side=-1; early.in.rate_dps*=-1; early.in.angle_deg*=-1;
          early.in.periodic_acceleration_dps2*=-1;
        }
        if (further_out) early.in.angle_deg+=1.4f*source;
        early.p.left.estimated=early.p.left.measured; early.p.right.estimated=early.p.right.measured;
        const auto prediction=early.check();
        assert(prediction.selected==second);
        if (second) {
          if (further_out) {
            assert(prediction.evidence==Evidence::PredictedArcShortfall);
            assert(prediction.predicted_transfer_ms>20 && prediction.predicted_transfer_ms<24);
          } else {
            assert(prediction.evidence==Evidence::MeasuredArcShortfall && prediction.predicted_transfer_ms==0);
          }
          assert(prediction.loss_cap_ms>60 && prediction.loss_cap_ms<70);
        }
      }
    }
  }
}

static void testEventEnergyBetweenFootUpdates() {
  for (int source:{-1,1}) {
    for (int mode=0;mode<5;++mode) {
      Fixture f;
      f.in.event_energy=true; f.in.side=source; f.in.current_rise_tau_s=.0316522f;
      f.in.peak_deg=9.f;
      Choice result;
      for (unsigned ms=300;ms<=334;ms+=2) {
        if (ms==300 || ms==326) {
          f.frame(ms==300?12:13,ms);
          f.p.scheduled_us=f.p.epoch_us+(ms==300?300000:325000);
          const bool receiving_lower=mode==1;
          f.p.left.estimated=f.in.foot.left_deg=source>0 && receiving_lower?12.f:0.f;
          f.p.right.estimated=f.in.foot.right_deg=source<0 && receiving_lower?12.f:0.f;
        }
        f.in.now=ms; f.in.sample_us=f.p.epoch_us+1000u*ms;
        const float dt=(ms-300)*.001f;
        f.in.rate_dps=-source*(20.f-(mode==2?1.f:100.f)*dt);
        f.in.angle_deg=source*(4.f-20.f*dt+50.f*dt*dt);
        f.in.periodic_acceleration_dps2=NAN; // gyro evidence accumulates between camera packets
        if (mode==3) f.in.foot.right_detected=false;
        if (mode==4) f.in.current_rise_tau_s=.2f;
        result=f.check();
        if (result.selected) break;
        assert(!f.check().selected); // A repeated acquisition contributes no time.
        f.in.sample_us+=350;
        result=f.check(); // Another legitimate acquisition in the same millisecond.
        if (result.selected) break;
      }
      if (mode<2) {
        // 18 ms minimum slope plus 6 ms of persistent deficit, independent of
        // when the next 25 ms foot slot happens to arrive.
        assert(result.selected && f.in.now>=324 && f.in.now<=332);
        const auto expected=mode==1?Evidence::MeasuredArcShortfall:Evidence::ImuCenterShortfall;
        assert(result.evidence==expected);
        assert(mode==1?result.terminal_deg*source<0:result.terminal_deg==0);
        assert(result.request_j>0 && result.loss_cap_ms && result.response_window_ms>35);
        f.observer.consume(f.in.run_id,f.in.peak_ms);
        assert(!f.check().selected);
      } else assert(!result.selected);
    }
  }
}

// Last unpowered gyro observations before two stopped rightward transfers.
// Use their actual camera packets and clocks; omit the 40 Hz derivative to
// exercise the independent gyro route. The measurements end before the
// original outputs were accepted at 11135 and 19099 ms respectively.
static void testRecordedRightApproaches() {
  struct Tick {uint32_t ms,us,age;float angle,speed,fore;};
  struct Foot {uint32_t published,image,sequence,ready_ms;float left,right;};
  const auto replay=[](uint32_t epoch,uint32_t peak,float peak_deg,const Tick* ticks,unsigned n,
                       const Foot* packets,unsigned count) {
    Fixture f; f.p.epoch_us=epoch; f.in.event_energy=true; f.in.current_rise_tau_s=.0316522f;
    f.in.side=-1; f.in.peak_ms=peak; f.in.peak_deg=peak_deg; f.in.periodic_acceleration_dps2=NAN;
    f.in.target_j=.000733424f;
    unsigned j=0;
    for (unsigned i=0;i<n;++i) {
      const auto& s=ticks[i];
      while (j+1<count && packets[j+1].published<=s.us+s.age) ++j;
      const auto& p=packets[j];
      f.in.now=s.ms; f.in.sample_us=s.us; f.in.sample_age_us=s.age;
      f.in.angle_deg=s.angle; f.in.rate_dps=s.speed; f.in.fore_aft_deg=s.fore;
      f.p.count=j+1; f.p.scheduled_us=epoch+((p.published-epoch)/25000)*25000;
      f.p.published_us=p.published;
      f.p.left.sequence=f.p.right.sequence=f.in.foot.sequence=p.sequence;
      f.p.left.image_us=f.p.right.image_us=f.in.foot.image_us=p.image;
      f.in.foot.frame_ms=(p.image-epoch)/1000; f.in.foot.ready_ms=p.ready_ms;
      f.p.left.estimated=f.in.foot.left_deg=p.left; f.p.right.estimated=f.in.foot.right_deg=p.right;
      const auto action=f.check();
      if (action.selected) {
        assert(action.evidence==Evidence::MeasuredArcShortfall && action.request_j>0 &&
               action.loss_cap_ms>0 && action.terminal_deg>0);
        return s.ms;
      }
    }
    return 0u;
  };
  const Tick run1[]={
      {11079,80429696,1520,-8.29f,16.3786f,.969f}, {11081,80431713,1892,-8.26f,17.0512f,.999f},
      {11083,80434569,1426,-8.20f,19.4325f,1.039f}, {11089,80439652,1419,-8.13f,14.3335f,1.099f},
      {11091,80441760,1302,-8.10f,14.9425f,1.129f}, {11094,80443727,3078,-8.06f,17.9873f,1.149f},
      {11101,80451729,1346,-7.91f,16.0605f,1.259f}, {11103,80453655,1841,-7.88f,18.7236f,1.279f},
      {11106,80456773,2140,-7.81f,20.2142f,1.319f}, {11111,80461711,1413,-7.72f,16.4422f,1.369f},
      {11113,80463655,1477,-7.69f,16.7785f,1.389f}, {11116,80466886,1933,-7.62f,17.9419f,1.409f},
      {11121,80471730,2070,-7.55f,14.6698f,1.439f}, {11123,80473645,2054,-7.52f,14.0063f,1.439f},
      {11128,80478683,2032,-7.43f,15.5696f,1.459f}};
  const Foot feet1[]={{80430122,80401458,3319,11076,-.087f,10.907f},{80454080,80421750,3320,11095,-.092f,10.902f},
                      {80479165,80442139,3321,11118,-.074f,10.869f}};
  assert(replay(69353872,11021,8.75348f,run1,15,feet1,3)==11128);
  const Tick run2[]={
      {19056,97050619,1387,-9.43f,22.7682f,.417f},{19061,97055610,2155,-9.33f,21.1049f,.437f},
      {19066,97060624,2070,-9.20f,23.1591f,.467f},{19072,97067567,1296,-9.03f,24.7678f,.517f},
      {19078,97072590,1902,-8.91f,23.8771f,.557f},{19084,97077585,3345,-8.79f,21.9411f,.607f},
      {19089,97082604,2427,-8.69f,20.1596f,.657f},{19096,97090495,2237,-8.51f,20.2324f,.737f}};
  const Foot feet2[]={{97048739,97019753,4117,19048,-.098f,13.266f},{97073088,97040107,4118,19065,-.070f,13.194f}};
  assert(replay(77997780,18990,10.40681f,run2,8,feet2,2)==19096);
}

static void testReleaseOnObservedCarry() {
  PostAidObserver observer;
  constexpr float terminal=-1.9f,decel=112.f;
  const auto sample=[&](uint32_t us,uint32_t age,uint32_t since_start,float rate) {
    return observer.releaseOnCarry(us,age,since_start,2.5f,rate,terminal,decel);
  };
  assert(!canCoastToArc(2.5f,-18.9f,terminal,decel));
  assert(!canCoastToArc(2.5f,40.f,terminal,decel));
  assert(!canCoastToArc(2.5f,-40.f,NAN,decel));
  assert(!sample(100,2000,2,-40)); // Could have been acquired before output.
  assert(!sample(3100,0,5,-40));
  assert(!sample(3100,0,5,-40)); // Re-reading a sample is not confirmation.
  assert(!sample(6100,0,8,-18)); // Insufficient momentum breaks the pair.
  assert(!sample(9100,0,11,-40));
  assert(!sample(20100,0,22,-40)); // Missing the gyro deadline starts a new pair.
  assert(!sample(22100,10001,24,-40));
  assert(!sample(24100,0,26,-40));
  assert(sample(26100,0,28,-40));
  observer.arm(5633,5832,18.32f,96.9e-6f);
  assert(!sample(UINT32_MAX-999,0,6,-40));
  assert(sample(1000,0,8,-40));
}

static void testPostAidReplan() {
  // First aid at 5.690 s in 41749536, completed at 5.714. Fresh foot
  // packets and the body speeds downstream of its actual release.
  for (unsigned mode=0;mode<9;++mode) {
    Fixture f;PostAidObserver observer;
    f.in.peak_ms=5554;f.in.current_rise_tau_s=.0316522f;
    f.in.peak_deg=8.68f;f.in.fore_aft_deg=-.42f;f.in.target_j=.000386192f;
    observer.arm(5554,5714,17.75961f,mode==3?.0001f:.000030233f);
    const auto frame=[&](unsigned i,unsigned time,float angle,float speed,float decel) {
      f.frame(229+i,time);
      f.p.scheduled_us=f.p.epoch_us+(5725+25*i)*1000;
      f.in.angle_deg=angle;f.in.rate_dps=-speed;f.in.periodic_acceleration_dps2=decel;
      f.p.left.measured=f.p.left.estimated=f.in.foot.left_deg=4.6f;
      f.p.right.measured=f.p.right.estimated=f.in.foot.right_deg=0;
    };
    frame(0,5727,5.85f,28.85678f,-416.95f);
    assert(!observer.observe(f.in,f.in.sample_us).selected);
    frame(1,5751,5.195f,23.99939f,195.2796f);
    if (mode==6) f.p.left.measured=0;
    assert(!observer.observe(f.in,f.in.sample_us,120).selected);
    if (mode==1) {f.in.rate_dps=1;assert(!observer.observe(f.in,f.in.sample_us,89).selected);}
    const uint64_t old=f.p.left.image_us;
    frame(2,5779,4.639537f,15.64708f,309.0815f);
    if (mode==2) f.p.left.image_us=f.p.right.image_us=old;
    if (mode==4) f.in.current_rise_tau_s=.09f;
    if (mode==5) f.in.active=false;
    if (mode==7) f.in.sample_age_us=10001;
    const auto choice=observer.observe(f.in,f.in.sample_us,mode==8?NAN:89.f);
    if (mode) {assert(!choice.selected);continue;}
    assert(choice.selected && choice.evidence==Evidence::PostAidShortfall && choice.loss_cap_ms==45);
    assert(choice.request_j>100.e-6f && choice.request_j<110.e-6f && choice.gross_work_limit_j>choice.request_j);
    assert(!observer.observe(f.in,f.in.sample_us,89).selected);
    frame(3,5804,4.32f,9.05f,260.f);
    assert(!observer.observe(f.in,f.in.sample_us,67).selected);
  }
}

// Production inverse and wheel state at the last aid in run 135284989.
// None of these observations comes from after the decision.
struct ApproachFixture {
  receiving_arc_aid::Input arc;
  return_crossing_work::Reference source;
  lateral_energy::Geometry geometry;
  lateral_energy::CurrentTable current;
  walking_return_energy::Input in;
  walking_return_energy::Decision selected;
  wheel_cycle_guard::Controller wheel,chosen;
  uint16_t width=0,reserve=20;
  float fore_rate_dps=5.238708f;
  ApproachFixture() {
    assert(current.prepare(.031652216f));
    in.side=-1;in.target_deg=5;in.body_angle_deg=3.97138f;in.rate_dps=18.35050f;
    in.previous_peak_deg=7.26871f;in.same_side_peak_deg=3.62515f;
    in.initial_current_ma=-.724452f;in.goal_current_ma=341.34189f;in.return_work_j=.000015804f;
    selected=half_cycle_energy_budget::decideReturnAid(geometry,current,in);
    assert(selected.valid && selected.width_ms==17);
    wheel.limit(1,-602.23f,true,4447,30);
    chosen=wheel;width=chosen.limit(-1,-1.79f,true,4869,selected.width_ms);
    assert(width==15);
    arc.side=-1;arc.observed_shape=true;arc.body_deg=in.body_angle_deg;arc.speed_dps=in.rate_dps;
    arc.decel_dps2=72.57216f;arc.fore_aft_deg=-.5252169f;
    arc.left_deg=2.85686f;arc.right_deg=-.18851f;arc.left_est=2.838892f;arc.right_est=-.1696107f;
    arc.left_rate=-.7188846f;arc.right_rate=.7560334f;arc.base_width_ms=width;
    arc.base_j=in.return_work_j;arc.target_j=selected.target_j;
    source.observe(3168,3321,2.86886f,31.3949f,selected.target_j,true);
    assert(receiving_arc_aid::evaluate(arc).reason==receiving_arc_aid::Reason::NotReceiving);
  }
  return_crossing_work::Audit choose() {
    return return_crossing_work::applyApproach(arc,source,4670,4869,80,reserve,-1.79f,
        wheel,chosen,geometry,current,in,selected,width,fore_rate_dps);
  }
};

static void testApproachingAidWork() {
  ApproachFixture f;
  const auto audit=f.choose();
  assert(audit.transfer_ms>37 && audit.transfer_ms<41 && audit.terminal_deg<-1.89f);
  assert(audit.base_ms==15 && audit.final_ms==f.width && f.width>audit.base_ms);
  assert(audit.zero_ms==3168 && audit.arc_request_j>f.arc.base_j && audit.request_j>audit.arc_request_j);
  assert(f.width==34 && std::fabs(audit.request_j-.000080794f)<1.e-8f);
  const auto delivered=half_cycle_energy_budget::evaluateReturnAidWidth(f.geometry,f.current,f.in,f.width);
  assert(delivered.valid && delivered.charge_supported && delivered.predicted_work_j>f.arc.base_j);

  ApproachFixture no_source;no_source.source={};
  const auto geometric=no_source.choose();
  assert(!geometric.zero_ms && geometric.request_j==geometric.arc_request_j);
  assert(no_source.width>15 && no_source.width<f.width);
  ApproachFixture room;room.reserve=62;assert(room.choose().final_ms==18);
  ApproachFixture no_room;no_room.reserve=65;assert(!no_room.choose().final_ms && no_room.width==15);
  ApproachFixture delayed;delayed.arc.left_est=1.9f;assert(!delayed.choose().final_ms && delayed.width==15);
  ApproachFixture opening;opening.arc.left_rate=-60;assert(!opening.choose().final_ms && opening.width==15);
  ApproachFixture pitching;pitching.fore_rate_dps=-15;assert(!pitching.choose().final_ms && pitching.width==15);
  ApproachFixture unknown_pitch;unknown_pitch.fore_rate_dps=NAN;assert(!unknown_pitch.choose().final_ms);
  ApproachFixture disabled;disabled.arc.observed_shape=false;assert(!disabled.choose().final_ms);
  ApproachFixture stopped;stopped.arc.decel_dps2=900;assert(!stopped.choose().final_ms);
  ApproachFixture already_lower;already_lower.arc.body_deg=2.5f;assert(!already_lower.choose().final_ms);
  ApproachFixture invalid;invalid.arc.left_est=NAN;assert(!invalid.choose().final_ms);
  ApproachFixture strong;strong.in.same_side_peak_deg=5.1f;assert(!strong.choose().final_ms);
}

static void testPostAidWork() {
  ApproachFixture f;
  auto in=f.in;
  in.initial_current_ma=89;in.goal_current_ma=336.3025f;
  in.rate_dps=15.64708f;in.body_angle_deg=4.639537f;in.return_work_j=105.e-6f;in.cap_ms=45;
  const float limit=.5f*.000386192f-.000030233f;
  const auto raw=half_cycle_energy_budget::selectPostAid(f.geometry,f.current,in,limit);
  assert(raw.valid && raw.width_ms==45 && raw.unmet_j>0);
  const auto guarded=half_cycle_energy_budget::selectPostAid(f.geometry,f.current,in,limit,34);
  const float coast=half_cycle_energy_budget::postAidCoastWork(in.rate_dps,in.initial_current_ma,34);
  assert(guarded.valid && guarded.charge_supported && guarded.predicted_work_j<limit);
  assert(std::fabs(guarded.predicted_work_j-coast-49.9e-6f)<.15e-6f);
  assert(std::fabs(guarded.unmet_j-55.1e-6f)<.15e-6f);
  const auto restricted=half_cycle_energy_budget::selectPostAid(f.geometry,f.current,in,70e-6f);
  assert(restricted.valid && restricted.width_ms<34 && restricted.predicted_work_j<=70e-6f);
  assert(!half_cycle_energy_budget::selectPostAid(f.geometry,f.current,in,70e-6f,34).valid);
  in.initial_current_ma=-10;
  assert(!half_cycle_energy_budget::selectPostAid(f.geometry,f.current,in,limit).valid);
}

static void testPassageWork() {
  ApproachFixture f;
  using namespace return_crossing_work;
  MainPassages passages;
  passages.observe(100,200,1.f,18.f,.00034f,40,85.e-6f,true); // Did not reach the receiving arc.
  passages.observe(100,200,3.f,18.f,.00034f,40,85.e-6f,false); // Unfinished or unqualified pulse.
  assert(!passages.recent[0].zero_ms);
  passages.observe(100,200,3.f,18.f,.00034f,40,85.e-6f,true);
  passages.observe(50,180,4.f,23.f,.00034f,50,110.e-6f,true); // Out of order.
  assert(passages.recent[0].zero_ms==100 && !passages.recent[1].zero_ms);
  f.arc.body_deg=f.in.body_angle_deg=4.76397f; f.arc.speed_dps=f.in.rate_dps=20.1508f;
  f.arc.decel_dps2=55.27f;f.arc.fore_aft_deg=-.45944f;
  f.arc.left_deg=3.11881f;f.arc.right_deg=f.arc.right_est=-.15315f;f.arc.left_est=3.06555f;
  f.arc.left_rate=-2.1305f;f.arc.right_rate=0;
  f.in.previous_peak_deg=7.44456f;f.in.same_side_peak_deg=3.65731f;
  f.in.return_work_j=7.947e-6f;f.in.initial_current_ma=-1.0831f;f.in.goal_current_ma=340.8839f;
  f.selected=half_cycle_energy_budget::decideReturnAid(f.geometry,f.current,f.in);
  f.wheel.reset(); f.wheel.limit(1,-596.2f,true,2631,26);
  f.chosen=f.wheel;f.width=f.chosen.limit(-1,-18.81f,true,3022,f.selected.width_ms);
  assert(f.width==11);
  const auto plan=[](ApproachFixture& data,const MainPassages& refs,unsigned now,uint16_t envelope) {
    return applyPassage(data.arc,refs,now-167,now,envelope,-18.81f,data.wheel,data.chosen,
        data.geometry,data.current,data.in,data.selected,data.width);
  };
  const float old_target=lateral_energy::potential(f.geometry,4.5f);
  passages={};passages.observe(1351,1512,3.3728f,19.13394f,old_target,40,85.456e-6f,true);
  auto copy=f;
  const auto joint=plan(copy,passages,3022,80);
  assert(joint.final_ms==21 && joint.passage_main_ms==40 && joint.passage_reserve_ms==54);
  assert(joint.zero_ms==1351 && joint.passage_main_j>=85.456e-6f+f.selected.target_j-old_target);
  assert(joint.passage_zero_dps>16 && joint.passage_zero_dps<joint.speed_dps);
  assert(joint.final_ms+joint.passage_reserve_ms<=80);
  // Without enough time for the second event, keep all original output state.
  copy=f;assert(!plan(copy,passages,3022,70).final_ms && copy.width==11);
  assert(copy.selected.width_ms==f.selected.width_ms && copy.chosen.legacyWidth()==f.chosen.legacyWidth());
  copy=f;copy.arc.left_est=copy.arc.right_est;assert(!plan(copy,passages,3022,80).final_ms);
  copy=f;copy.arc.decel_dps2=10;assert(!plan(copy,passages,3022,80).final_ms);
  MainPassages stale;stale.observe(600,1512,3.f,19.f,old_target,40,85.e-6f,true);
  assert(!plan(f,stale,5600,80).final_ms);
  MainPassages future;future.observe(2700,2950,3.f,19.f,old_target,40,85.e-6f,true);
  assert(!plan(f,future,3022,80).final_ms);
  passages.recent[0].target_j=f.selected.target_j*1.2f;
  assert(!plan(f,passages,3022,80).final_ms);
  passages.recent[0].target_j=old_target;passages.recent[0].main_j=1;
  assert(!plan(f,passages,3022,80).final_ms); // Required charge above the measured range.
}

static void testPostAidPassage() {
  using namespace return_crossing_work;
  lateral_energy::CurrentTable current;
  assert(current.prepare(.031652216f));
  walking_return_energy::Input in;
  in.side=-1;in.body_angle_deg=1.5f;in.rate_dps=14;
  in.initial_current_ma=60;in.goal_current_ma=330;in.cap_ms=40;
  constexpr float target=.00034f, gross_limit=.00015f;
  MainPassages refs;
  refs.observe(1300,1450,3.f,18.f,target,38,.00007f,true);
  const auto plan=[&](uint16_t envelope,float decel=120.f,uint16_t width=40) {
    return planPostAidPassage(refs,2000,2200,envelope,current,in,target,gross_limit,decel,width);
  };
  const auto fit=plan(70);
  assert(fit.zero_ms==1300 && fit.peak_ms==1450 && fit.base_ms==40 && fit.final_ms==29);
  assert(fit.passage_reserve_ms==38 && fit.passage_main_ms==38 && fit.passage_zero_dps==18);
  assert(std::fabs(fit.request_j-32.177e-6f)<1.e-8f && fit.final_ms+fit.passage_reserve_ms<=70);
  const auto coeff=lateral_energy::coefficients(-1);
  const auto gain=[&](unsigned width) {
    const float q=lateral_energy::charge(current,width,in.initial_current_ma,in.goal_current_ma);
    return lateral_energy::work(coeff,in.rate_dps*lateral_energy::kRadPerDeg,q)
        -half_cycle_energy_budget::postAidCoastWork(in.rate_dps,in.initial_current_ma,width);
  };
  assert(gain(fit.final_ms-1)<fit.request_j && gain(fit.final_ms)>=fit.request_j);
  assert(plan(70,85).final_ms<fit.final_ms && plan(70,145).final_ms>fit.final_ms);
  assert(!plan(66).final_ms && !plan(70,120,20).final_ms); // No jointly feasible split.
  assert(!plan(80).final_ms); // Existing guarded command already leaves room.
  assert(!plan(70,NAN).final_ms && !plan(70,120,41).final_ms);
  refs.recent[0].target_j=target-.00001f;
  const auto raised=plan(73);
  assert(raised.final_ms==fit.final_ms && raised.passage_reserve_ms>fit.passage_reserve_ms);
  assert(std::fabs(raised.passage_main_j-.00008f)<1.e-8f);
  refs.recent[0].target_j=target+.00001f;
  assert(!plan(70).final_ms);
  refs.recent[0].target_j=target;
  assert(!planPostAidPassage(refs,6000,6200,70,current,in,target,gross_limit,120,40).final_ms);
  assert(!planPostAidPassage(refs,1400,1700,70,current,in,target,gross_limit,120,40).final_ms);
  assert(!planPostAidPassage(refs,2000,2200,70,current,in,target,1.e-6f,120,40).final_ms);
  // If a different proven passage fits the original width, preserve it.
  refs.observe(1600,1750,3.f,18.f,target,20,20.e-6f,true);
  assert(!plan(70).final_ms);
  in.initial_current_ma=NAN;
  assert(!plan(70).final_ms);
}

static void testMeasuredArcPriority() {
  // The matched 195727101 return reached ZERO. The same 80 ms envelope
  // and old 58 ms reserve already paid the minimum work for that event.
  walking_return_energy::Input in;
  in.side=-1;in.rate_dps=12.278204f;in.body_angle_deg=2.145408f;
  in.previous_peak_deg=6;in.same_side_peak_deg=4;in.target_deg=4.5f;
  in.initial_current_ma=-.2046f;in.goal_current_ma=343.6316f;
  in.cap_ms=80;in.return_work_j=42.812e-6f;
  lateral_energy::Geometry geometry;lateral_energy::CurrentTable current;
  assert(current.prepare(.031652216f));
  wheel_cycle_guard::Controller wheel;wheel.limit(1,-426.91f,true,1756,15);
  const auto plan=[&](float previous,float latest,unsigned reserve) {
    return return_crossing_work::prioritizeMeasuredArc(geometry,current,in,previous,latest,reserve,-26.02f,2228,wheel);
  };
  const auto matched=plan(83.46254f,95.57413f,58);
  assert(matched.base_ms==21 && matched.base_work_j>matched.zero_work_j && !matched.cap_ms);
  assert(!plan(NAN,95,80).cap_ms && !plan(84,0,80).cap_ms);
  assert(!plan(84,700,80).cap_ms); // Too little time for the current to rise.
  assert(!plan(84,95,0).cap_ms);  // Nothing to recover from a later event.
  in.side=1;
  assert(!plan(84,95,80).cap_ms);
}

// The 18.279 s loss in 44453706 leaves 31.5 ms until predicted reversal.
// A missing, expired or opposing current cannot advance the decision.
static void testPostAidWithResidualCurrent() {
  for (unsigned mode=0;mode<6;++mode) {
    Fixture f; PostAidObserver observer;
    f.in.peak_ms=18005; f.in.peak_deg=7.964f; f.in.target_j=432.975e-6f;
    f.in.current_rise_tau_s=.0316522f;
    f.in.current_goal_ma=mode==4?NAN:352.7842f;
    observer.arm(18005,18211,18.5782f,53.855e-6f);
    for (bool last:{false,true}) {
      f.frame(last?731:730,last?18279:18252);
      f.p.scheduled_us=f.p.epoch_us+(last?18275000:18250000);
      f.p.left.measured=f.p.left.estimated=f.in.foot.left_deg=last?1.92f:2.48f;
      f.p.right.measured=f.p.right.estimated=f.in.foot.right_deg=last?-.55f:-.59f;
      f.in.fore_aft_deg=last?.73f:.64f;
      f.in.angle_deg=last?2.4463f:3.0487f;
      f.in.rate_dps=last?-13.3366f:-25.1405f;
      f.in.periodic_acceleration_dps2=last?423.3985f:383.4531f;
      f.in.current_age_us=mode==3?50001:5386;
      const float current=mode==1?0.f:mode==2?-95.f:last?95.f:170.f;
      const auto result=observer.observe(f.in,f.in.sample_us,current,true,mode!=5);
      assert(result.selected==(last && mode==0));
      if (result.selected) {
        assert(result.loss_cap_ms==26 && result.response_window_ms>28 && result.response_window_ms<29);
        assert(result.evidence==Evidence::ContinuationShortfall && result.request_j>0);
      }
    }
  }
}

int main() {
  testRecordedRightApproaches();
  testEventEnergyApproach();
  testEventEnergyBetweenFootUpdates();
  testPostAidWithResidualCurrent();
  testPostAidPassage();
  testMeasuredArcPriority();
  testPredictedReturn();
  testPostAidReplan();
  testReleaseOnObservedCarry();
  testPostAidWork();
  testApproachingAidWork();
  testPassageWork();
  Fixture ok; ok.seed(); ok.frame(13,326);
  const auto hit=ok.check();
  assert(hit.selected && hit.evidence==Evidence::MeasuredArcShortfall);
  assert(std::fabs(hit.stopping_distance_deg-1.5f)<.0001f);
  assert(hit.request_j>0 && hit.request_j<=ok.in.target_j*.25f);
  assert(!ok.check().selected);
  ok.observer.consume(1,140); ok.frame(14,351); assert(!ok.check().selected);
  ok.frame(15,376); assert(!ok.check().selected);

  Fixture skipped; skipped.seed(); skipped.frame(13,351); assert(!skipped.check().selected);
  skipped.frame(14,376); assert(skipped.check().selected);
  Fixture packet; packet.seed(); packet.frame(14,326); assert(!packet.check().selected);
  Fixture shared; shared.seed(); shared.frame(13,326);
  shared.p.left.image_us=shared.p.right.image_us=shared.in.foot.image_us-=25000;
  assert(!shared.check().selected); shared.frame(14,351); assert(!shared.check().selected);

  Fixture missed; missed.seed(); missed.in.foot.left_detected=false;
  assert(!missed.check().selected); missed.in.foot.left_detected=true;
  missed.frame(13,326); assert(!missed.check().selected);
  Fixture range; range.seed(); range.in.foot.right_range_ok=false; assert(!range.check().selected);
  range.in.foot.right_range_ok=true; range.frame(13,326); assert(!range.check().selected);
  Fixture reversed; reversed.seed(); reversed.in.rate_dps=2; assert(!reversed.check().selected);
  reversed.in.rate_dps=-15; reversed.frame(13,326); assert(!reversed.check().selected);
  Fixture new_raw; new_raw.seed(); new_raw.frame(13,326); ++new_raw.in.foot.sequence;
  assert(!new_raw.check().selected);
  Fixture coast; coast.seed(); coast.frame(13,326); coast.in.rate_dps=-22; assert(!coast.check().selected);
  Fixture imu; imu.seed(); imu.frame(13,326); imu.in.sample_age_us=10001; assert(!imu.check().selected);
  Fixture expired; expired.seed(); expired.frame(13,326);
  expired.p.left.image_us=expired.p.right.image_us=expired.in.foot.image_us=expired.in.sample_us-75001;
  assert(!expired.check().selected);
  Fixture stopped; stopped.seed(); stopped.frame(13,326); stopped.in.rate_dps=0; assert(!stopped.check().selected);
  Fixture other_side; other_side.seed(); other_side.frame(13,326); other_side.in.side=-1; assert(!other_side.check().selected);
  Fixture startup; startup.seed(); startup.frame(13,326); startup.in.peak_ms=310; assert(!startup.check().selected);
}
