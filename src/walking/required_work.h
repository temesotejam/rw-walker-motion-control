#pragma once

// 4. Required work: nominal peak energy and predicted arrival energy -> joules to add.
// A return that would stop short has a separate local work demand.

#include "walking/coast_motion.h"
#include "models/lateral_energy_control.h"
#include <algorithm>

namespace walking_energy_policy_v15 {
// Numerical tolerance when comparing a predicted work with a request.
constexpr float kEnergyRoundoffJ=1e-9f;
}

namespace walking_energy_policy {
constexpr char kRevision[]="walking_peak_rate_energy_v14";
constexpr float kCommonPeakFeedbackGain=.25f;
constexpr float kRedistributionGain=.125f;
enum class Reason : uint8_t { Invalid,Coast,Drive,CapLimited };
struct Input {
  int8_t side=0; // Intended NEXT body peak side; rate is a magnitude.
  float rate_dps=NAN,body_angle_deg=NAN,target_deg=NAN;
  float previous_peak_deg=NAN,same_side_peak_deg=NAN; // Peak amplitudes >=0.
  // Signed relative to intended excitation. Never abs() a residual current.
  float initial_current_ma=NAN,goal_current_ma=NAN;
  float extra_energy_j=0;
  uint16_t cap_ms=kMaxPulseMs;
  bool event_energy=false; // Fixed coast baseline plus work from the current pulse.
  float pulse_residual_j=0; // Previous matched same-side ordinary ZERO, after its dead band.
  // Optional arrival-energy reference for the strong (right-foot) swing.
  float strong_swing_target_j=NAN;
  // At a real ZERO the foot controller can replace the nominal pulse work
  // with a bounded correction to the work of the already guarded pulse.
  float foot_pulse_work_j=NAN;
};

// Bias acts on the energy gained during a pulse. At zero work its effect is zero.
inline float correctedPulseWork(float nominal_j, float residual_j) {
  const float bound=.5f*nominal_j;
  return nominal_j+std::fmax(-bound,std::fmin(bound,residual_j));
}

inline float nominalPulseRequest(float deficit_j, float residual_j) {
  return std::fmax(deficit_j/1.5f,std::fmin(2.f*deficit_j,deficit_j-residual_j));
}
struct Decision {
  bool valid=false,selected=false,coast=false,saturated=false,extrapolated=false;
  bool rate_supported=false,charge_supported=false,early_state_transfer=false;
  bool passive_rate_supported=false,work_rate_supported=false,passive_intercept_rolloff=false;
  bool coast_residual_modelled=false,extra_energy_clamped=false;
  Reason reason=Reason::Invalid;
  uint16_t width_ms=0,evaluations=0;
  float peak_energy_j=NAN,same_side_peak_energy_j=NAN;
  float mean_peak_energy_j=NAN,side_imbalance_j=NAN;
  float common_correction_j=0,redistribution_j=0;
  float potential_j=NAN,effective_kinetic_j=NAN,fitted_offset_j=NAN;
  float passive_omega2_coefficient=NAN;
  float available_j=NAN,target_j=NAN,peak_correction_j=0,extra_energy_j=0;
  float deficit_j=NAN,request_j=NAN,q_mas=0,predicted_work_j=0;
  float predicted_arrival_j=NAN,unmet_j=NAN,maximum_work_j=NAN;
  float coast_residual_q_mas=NAN,inbound_loss_proxy_j=NAN;

  // Signed deficit in joules, with a non-negative floor for a measured return shortfall.
  bool requestWork(float turn_j=0.f, float floor_j=0.f) {
    deficit_j=target_j+peak_correction_j+extra_energy_j-available_j;
    if (!std::isfinite(turn_j)) {
      valid=selected=false;
      return false;
    }
    deficit_j+=turn_j;
    request_j=std::fmax(floor_j,deficit_j);
    return true;
  }
};

inline bool computePeakWork(const lateral_energy::Geometry& geometry,
    const lateral_energy::CurrentTable& current, const Input& in, Decision& out) {
  if((in.side!=1 && in.side!=-1) || !current.ready || !in.cap_ms || in.cap_ms>kMaxPulseMs ||
     !std::isfinite(in.rate_dps) || in.rate_dps<=0 || !std::isfinite(in.body_angle_deg) ||
     !std::isfinite(in.target_deg) || in.target_deg<=0 ||
     (!in.event_energy && (!std::isfinite(in.previous_peak_deg) || in.previous_peak_deg<0 ||
       (!std::isnan(in.same_side_peak_deg) && (!std::isfinite(in.same_side_peak_deg) || in.same_side_peak_deg<0)))) ||
     !std::isfinite(in.initial_current_ma) || !std::isfinite(in.goal_current_ma) || in.goal_current_ma<=0 ||
     !std::isfinite(in.pulse_residual_j) ||
     (!in.event_energy && (!std::isfinite(in.extra_energy_j) || in.extra_energy_j<0)))return false;
  const auto c=lateral_energy::workCoefficients(in.side,in.event_energy);
  const auto passive=passiveCoefficients(in.side);
  const float omega=in.rate_dps*lateral_energy::kRadPerDeg;
  out.target_j=lateral_energy::potential(geometry,in.target_deg);
  out.potential_j=lateral_energy::potential(geometry,in.body_angle_deg);
  out.peak_energy_j=lateral_energy::potential(geometry,in.previous_peak_deg);
  if(!std::isfinite(out.target_j) || out.target_j<=0 || !std::isfinite(out.potential_j) ||
     (!in.event_energy && !std::isfinite(out.peak_energy_j)))return false;
  // Positive-rate callers include slow stall-rescue proposals; their detector
  // floors belong to the caller. Low-speed predictions remain extrapolations.
  // Low-rate walking fit throughout the current range, with out-of-domain
  // flags. Do not blend to the inconsistent old passive fit at35..45dps:
  // doing so decreases predicted energy when angular speed increases.
  out.passive_omega2_coefficient=passive.omega2_j;
  out.effective_kinetic_j=passive.omega2_j*omega*omega;
  const float scale=std::fmin(1.f,in.rate_dps/20.f);
  out.fitted_offset_j=passive.offset_j*scale*scale;
  out.passive_intercept_rolloff=in.rate_dps<20.f; // Unvalidated static-end rolloff.
  out.available_j=out.potential_j+out.effective_kinetic_j+out.fitted_offset_j;
  if (std::isfinite(out.peak_energy_j))
    out.inbound_loss_proxy_j=std::fmax(0.f,out.peak_energy_j-out.available_j);
  // This is an incoming-to-predicted-arrival discrepancy, not observed
  // mechanical dissipation. Do not subtract it again from the same surrogate.
  // Paired completed peaks describe cycle mean and side imbalance. They are
  // successive observations, not simultaneous independent energy reservoirs.
  // Common correction changes total excitation; redistribution changes sign
  // when the two side observations are exchanged and therefore sums to zero.
  if(!in.event_energy && std::isfinite(in.same_side_peak_deg)){
    out.same_side_peak_energy_j=lateral_energy::potential(geometry,in.same_side_peak_deg);
    if(!std::isfinite(out.same_side_peak_energy_j))return false;
    out.mean_peak_energy_j=.5f*(out.same_side_peak_energy_j+out.peak_energy_j);
    out.side_imbalance_j=.5f*(out.peak_energy_j-out.same_side_peak_energy_j);
    const float limit=.125f*out.target_j;
    const float common=kCommonPeakFeedbackGain*(out.target_j-out.mean_peak_energy_j);
    const float redistribution=kRedistributionGain*out.side_imbalance_j;
    out.common_correction_j=std::fmax(-limit,std::fmin(limit,common));
    out.redistribution_j=std::fmax(-limit,std::fmin(limit,redistribution));
    out.peak_correction_j=out.common_correction_j+out.redistribution_j;
  }
  if (!in.event_energy) {
    out.extra_energy_j=std::fmin(in.extra_energy_j,.5f*out.target_j);
    out.extra_energy_clamped=out.extra_energy_j!=in.extra_energy_j;
  }
  if (in.event_energy && !std::isnan(in.strong_swing_target_j)) {
    if (in.side!=-1 || !(in.strong_swing_target_j>0 && in.strong_swing_target_j<out.target_j))
      return false;
    out.peak_correction_j=in.strong_swing_target_j-out.target_j;
  }
  if (in.event_energy && !std::isnan(in.foot_pulse_work_j)) {
    if (!std::isfinite(in.foot_pulse_work_j) || in.foot_pulse_work_j<0) return false;
    out.peak_correction_j=out.available_j+in.foot_pulse_work_j-out.target_j;
  }
  out.requestWork();
  out.coast_residual_q_mas=in.initial_current_ma*kCoastFallTauS;
  // The inherited response was fitted to pulse-only Q, with pulse/coast effects
  // folded into its arrival response. Adding a fresh tail to its Q would
  // silently change that fit. Log the signed pre-existing coast residual as a
  // model gap; no zero-current or measured-work claim follows from width=0.
  out.coast_residual_modelled=false;
  out.passive_rate_supported=in.rate_dps>=passive.rate_min_dps && in.rate_dps<=passive.rate_max_dps;
  out.work_rate_supported=in.rate_dps>=c.rate_min_dps && in.rate_dps<=c.rate_max_dps;
  out.rate_supported=out.passive_rate_supported && out.work_rate_supported;
  out.early_state_transfer=std::fabs(in.body_angle_deg)>.01f;
  return true;
}
} // namespace walking_energy_policy

namespace walking_return_energy {
struct Input : walking_energy_policy::Input {
  float arrival_bias_j=0,return_work_j=0;
#if WALKING_TURN_OBSERVER
  // Signed change to the ordinary positive work request. Return aid has its own budget.
  float turn_adjustment_j=0;
#endif
};
using Decision=walking_energy_policy::Decision;

inline bool updateWorkRequest(Decision& out, const Input& in) {
  if (in.event_energy) return out.valid && out.requestWork();
#if WALKING_TURN_OBSERVER
  const float turn_j=in.turn_adjustment_j;
#else
  constexpr float turn_j=0.f;
#endif
  if(!out.valid || !std::isfinite(in.arrival_bias_j) || !std::isfinite(in.return_work_j) || in.return_work_j<0)
    {out.valid=out.selected=false;return false;}
  const float limit=.25f*out.target_j;
  out.available_j=std::fmax(0.f,out.available_j+std::fmax(-limit,std::fmin(limit,in.arrival_bias_j)));
  return out.requestWork(turn_j,std::fmin(.5f*out.target_j,in.return_work_j));
}

class ArrivalFeedback {
 public:
  void reset(){*this=ArrivalFeedback{};}
  float pulseResidual(int side,uint32_t now) const {
    if(side!=1 && side!=-1)return 0;
    const auto& p=pulse_[side>0];
    return p.ms && now>=p.ms && now-p.ms<=3000 ? p.j : 0.f;
  }
  void observePulse(int side,uint32_t peak_ms,float measured_j,float coast_j,float nominal_j,float target_j) {
    if((side!=1 && side!=-1) || !peak_ms || !std::isfinite(measured_j) || measured_j<0 ||
       !std::isfinite(coast_j) || coast_j<0 || !std::isfinite(nominal_j) ||
       !std::isfinite(target_j) || target_j<=0 || nominal_j<=.1f*target_j)return;
    auto& p=pulse_[side>0];
    if(peak_ms<=p.ms)return;
    const float error=measured_j-(coast_j+nominal_j);
    p.j=std::copysign(std::fmax(0.f,std::fabs(error)-.2f*target_j),error);
    p.ms=peak_ms;
  }
  float bias(int side,uint32_t now,float target_j)const{
    if((side!=1 && side!=-1) || !std::isfinite(target_j) || target_j<=0)return 0;
    const auto& s=state_[side>0];
    if(s.count<2 || now<s.ms || now-s.ms>3000)return 0;
    return std::fmax(-.25f*target_j,std::fmin(.25f*target_j,s.j));
  }
  void observe(int side,uint32_t now,float measured,float predicted,float applied,float target,bool matched){
    if(!matched || (side!=1 && side!=-1) || !std::isfinite(measured) || measured<0 ||
       !std::isfinite(predicted) || predicted<0 || !std::isfinite(applied) || !std::isfinite(target) || target<=0)return;
    auto& s=state_[side>0];
    if(s.ms && now<=s.ms)return;
    if(s.ms && now-s.ms>3000)s=State{};
    // Recover residual against the uncorrected model. Do not learn a residual
    // of the corrected model as though it were the full model bias.
    const float residual=std::fmax(-.5f*target,std::fmin(.5f*target,measured-predicted+applied));
    s.j=s.count?.75f*s.j+.25f*residual:residual;s.ms=now;if(s.count<255)++s.count;
  }
 private:
  struct PreviousPulse {float j=0;uint32_t ms=0;}; PreviousPulse pulse_[2];
  struct State{float j=0;uint32_t ms=0;uint8_t count=0;};State state_[2];
};
} // namespace walking_return_energy

// Extension of an already accepted return-aid event. No timing or current
// command is generated here. The trial data cover only motion to the left.
namespace receiving_arc_aid {
enum class Reason : uint8_t {
  Inactive, NoFreshShape, OutsideModel, NotReceiving, ShapeReturning,
  Eligible, NoMainRoom, NoWidthGain, Applied, UncertainPivot, CommandVeto
};
struct Input {
  int side=0;
  bool observed_shape=false;
#if SUPPORT_TRANSFER_STALL_V3
  uint16_t base_width_ms=0;  // Already selected after the wheel-speed guard.
#endif
  float body_deg=NAN, speed_dps=NAN, decel_dps2=NAN, fore_aft_deg=NAN;
  float left_deg=NAN, right_deg=NAN, left_est=NAN, right_est=NAN;
  float left_rate=NAN, right_rate=NAN, base_j=NAN, target_j=NAN;
};
struct Result {
  Reason reason=Reason::Inactive;
  float extra_j=0, terminal_deg=NAN, horizon_s=NAN;
#if SUPPORT_TRANSFER_STALL_V3
  bool extension_pivot_only=false;
#endif
};
inline Result evaluate(const Input& in) {
  Result out;
  if (in.side!=-1) return out;
  if (!in.observed_shape) {out.reason=Reason::NoFreshShape;return out;}
  if (!(in.body_deg>0 && in.body_deg<=12 && in.speed_dps>=3 && in.speed_dps<=35 &&
        std::isfinite(in.decel_dps2) && in.decel_dps2>0 &&
        std::fabs(in.fore_aft_deg)<=10 && std::fabs(in.left_deg)<=20 && std::fabs(in.right_deg)<=20 &&
        std::fabs(in.left_est)<=20 && std::fabs(in.right_est)<=20 &&
        std::fabs(in.left_rate)<=180 && std::fabs(in.right_rate)<=180 &&
        std::isfinite(in.base_j) && in.base_j>0 && std::isfinite(in.target_j) && in.target_j>0)) {
    out.reason=Reason::OutsideModel;return out;
  }
  const float gap=support_transfer_plan::supportGap(in.left_deg,in.right_deg,in.fore_aft_deg,in.body_deg);
  if (gap>=0 || in.left_deg-in.right_deg<3.f) {out.reason=Reason::NotReceiving;return out;}
  // Only ask whether the observed shape persists locally. In the stopped
  // trials the nominal ZERO time was beyond what the feet can be extrapolated to.
  out.horizon_s=std::fmin(support_transfer_plan::kForecastLimitMs*.001f,in.body_deg/in.speed_dps);
  const float left=in.left_est+in.left_rate*out.horizon_s;
  const float right=in.right_est+in.right_rate*out.horizon_s;
  if (std::fabs(left)>20 || std::fabs(right)>20) {out.reason=Reason::OutsideModel;return out;}
  if (in.left_est-in.right_est<3.f || left-right<3.f) {out.reason=Reason::ShapeReturning;return out;}
  const auto clearance=[&](float seconds) {
    return -support_transfer_plan::supportGap(in.left_est+in.left_rate*seconds,
        in.right_est+in.right_rate*seconds,in.fore_aft_deg,in.body_deg-in.speed_dps*seconds);
  };
  // Moving towards the left increases its clearance over the right at fixed
  // foot pitches: the right sole's horizontal coordinate exceeds the left's
  // over this roll range. Each sole's height changes by at most 28 mm/rad
  // with pitch: for |pitch|<=30 degrees its toe/heel derivative is bounded
  // by the 28 mm longitudinal edge distance (z in [-83,-75] mm).
  // Certify both halves if the full-interval bound is inconclusive.
  const float loss=28.f*lateral_energy::kRadPerDeg*(std::fabs(in.left_rate)+std::fabs(in.right_rate))*out.horizon_s;
  const float start=clearance(0);
  const float end=clearance(out.horizon_s);
  bool proven=start>0 && end>0 &&
      (start>loss || (start>.5f*loss && clearance(.5f*out.horizon_s)>.5f*loss));
#if SUPPORT_TRANSFER_STALL_V3
  // Both commands are identical up to base_width_ms. A receiving pivot need
  // only be certified where extending that pulse can change the current. The
  // same one-sided clearance-loss bound must cover every instant, including
  // the full possible pulse tail. Four equal intervals bound the extra cost.
  if (!proven && end>0 && in.base_width_ms>0 &&
      in.base_width_ms<walking_energy_policy::kMaxPulseMs &&
      out.horizon_s>=walking_energy_policy::kMaxPulseMs*.001f) {
    const float begin=in.base_width_ms*.001f;
    const float step=(out.horizon_s-begin)*.25f;
    const float bound=loss*(step/out.horizon_s);
    proven=true;
    for (unsigned i=0;i<4;++i) {
      if (!(clearance(begin+i*step)>bound)) {proven=false;break;}
    }
    out.extension_pivot_only=proven;
  }
#endif
  if (!proven) {
    out.reason=Reason::UncertainPivot;return out;
  }
  out.terminal_deg=support_transfer_plan::arcEntryDeg(in.side,in.left_deg+in.fore_aft_deg);
  const float extra=coast_motion::energyShortfall(in.side,std::fabs(out.terminal_deg),
      0.f,support_transfer_plan::kCarryDps,in.decel_dps2);
  out.extra_j=std::fmax(0.f,std::fmin(.5f*in.target_j-in.base_j,extra));
  out.reason=Reason::Eligible;
  return out;
}

class MainReserve {
 public:
  void observe(int side,bool assisted,uint32_t elapsed) {
    if ((side!=-1 && side!=1) || !elapsed) return;
    auto& state=side>0?right_:left_;
    const auto width=static_cast<uint16_t>(elapsed>walking_energy_policy::kMaxPulseMs ?
        walking_energy_policy::kMaxPulseMs:elapsed);
    if (width>state.any) state.any=width;
    if (assisted && width>state.assisted) state.assisted=width;
  }
  uint16_t forSide(int side) const {
    const auto& state=side>0?right_:left_;
    return state.assisted?state.assisted:(state.any?state.any:walking_energy_policy::kMaxPulseMs);
  }
 private:
  struct History { uint16_t assisted=0,any=0; };
  History left_,right_;
};

#if WALKING_RETURN_HISTORY
// Trial for a left return already certified by evaluate(). Each reference is
// a real aid plus its ordinary main and the measured following left peak.
struct ReturnState {
  uint32_t departure_ms=0, image_age_ms=0;
  float body_deg=NAN, speed_dps=NAN, left_deg=NAN, right_deg=NAN, fore_aft_deg=NAN;
  float deceleration=NAN, terminal_deg=NAN, target_j=NAN;
  ReturnState()=default;
  ReturnState(uint32_t departure,uint32_t age,float body,float speed,float left,float right,
              float fore_aft,float decel,float terminal,float target)
      : departure_ms(departure),image_age_ms(age),body_deg(body),speed_dps(speed),left_deg(left),
        right_deg(right),fore_aft_deg(fore_aft),deceleration(decel),terminal_deg(terminal),target_j(target) {}
  bool valid() const {
    return departure_ms && image_age_ms<=75 && body_deg>0 && body_deg<=12 &&
        speed_dps>=3 && speed_dps<=35 && std::fabs(left_deg)<=20 && std::fabs(right_deg)<=20 &&
        std::fabs(fore_aft_deg)<=10 && deceleration>0 && std::isfinite(deceleration) &&
        terminal_deg<0 && std::isfinite(terminal_deg) && target_j>0 && std::isfinite(target_j);
  }
};
struct HistoryChoice {
  uint32_t first_peak_ms=0, second_peak_ms=0;
  uint16_t limit_ms=0;
  float deceleration=0, request_j=0;
};
class ReturnHistory {
 public:
  // Called once at the end of each executed LEFT aid, including interrupted
  // or uncertified ones. Such a transfer breaks the consecutive pair.
  void completedAid(const ReturnState& state,uint32_t end,uint32_t elapsed,bool qualified) {
    if (!qualified || !state.valid() || end<=state.departure_ms ||
        end-state.departure_ms>1500 || elapsed==0 || elapsed>walking_energy_policy::kMaxPulseMs) {
      *this={};return;
    }
    if (pending_.end_ms || (recent_[1].peak_ms && state.departure_ms<=recent_[1].peak_ms))
      *this={};
    pending_.state=state;pending_.end_ms=end;
    pending_.peak_ms=0;pending_.elapsed_ms=static_cast<uint16_t>(elapsed);
  }
  void peak(int side,uint32_t t,float magnitude,uint32_t departure,uint32_t zero,bool matched_main) {
    if (!pending_.end_ms) return;
    const auto& state=pending_.state;
    if (!(matched_main && side==-1 && departure==state.departure_ms &&
          zero>=pending_.end_ms && t>zero && t-state.departure_ms<=1500 &&
          std::isfinite(magnitude) && magnitude>=-state.terminal_deg)) {
      *this={};return;
    }
    pending_.peak_ms=t;
    recent_[0]=recent_[1];recent_[1]=pending_;pending_={};
  }
  HistoryChoice compare(const ReturnState& state,uint32_t now) const {
    HistoryChoice out;
    if (!state.valid() || now<=state.departure_ms || now-state.departure_ms>1500 ||
        pending_.end_ms || !similar(recent_[0],state,now) || !similar(recent_[1],state,now)) return out;
    out.first_peak_ms=recent_[0].peak_ms;out.second_peak_ms=recent_[1].peak_ms;
    out.limit_ms=recent_[0].elapsed_ms<recent_[1].elapsed_ms?recent_[0].elapsed_ms:recent_[1].elapsed_ms;
    out.deceleration=std::fmin(recent_[0].state.deceleration,recent_[1].state.deceleration);
    if (out.deceleration<=state.deceleration) return out;
    const float work=return_crossing_work::energyShortfall(state.body_deg,state.terminal_deg,
        state.speed_dps,support_transfer_plan::kCarryDps,out.deceleration);
    out.request_j=std::fmin(.5f*state.target_j,std::fmax(0.f,work));
    return out;
  }
 private:
  struct Entry { ReturnState state; uint32_t end_ms=0,peak_ms=0; uint16_t elapsed_ms=0; };
  static bool similar(const Entry& entry,const ReturnState& state,uint32_t now) {
    if (!entry.peak_ms || entry.peak_ms>=state.departure_ms || now-entry.peak_ms>4000) return false;
    const auto& ref=entry.state;
    return std::fabs(ref.body_deg-state.body_deg)<=1.f && std::fabs(ref.speed_dps-state.speed_dps)<=3.f &&
        std::fabs(ref.left_deg-state.left_deg)<=2.f && std::fabs(ref.right_deg-state.right_deg)<=2.f &&
        std::fabs(ref.fore_aft_deg-state.fore_aft_deg)<=1.f &&
        std::fabs(static_cast<float>(ref.image_age_ms)-state.image_age_ms)<=25.f &&
        std::fabs(ref.target_j-state.target_j)<1.e-9f;
  }
  Entry recent_[2]{},pending_{};
};
#endif

#if SUPPORT_TRANSFER_ARC_FEEDBACK
// Compare the endpoint of a completed leftward assisted transfer with its
// own predicted arc entry. A new real aid replaces the previous evidence.
class ArrivalFeedback {
 public:
  struct Credit {
    uint32_t peak_ms=0, elapsed_ms=0;
    float missing_j=0, previous_work_j=0;
  };
  void completedAid(uint32_t departure, uint32_t end, float terminal,
                    uint32_t elapsed, float work) {
    *this=ArrivalFeedback{};
    if (!(departure && end>departure && end-departure<=1500 && elapsed && elapsed<=80 &&
          terminal<0 && std::isfinite(terminal) && work>0 && std::isfinite(work))) return;
    departure_ms_=departure; aid_end_ms_=end; terminal_deg_=terminal;
    credit_.elapsed_ms=elapsed; credit_.previous_work_j=work;
  }
  void peak(const lateral_energy::Geometry& geometry, int side, uint32_t time,
            float magnitude, uint32_t main_departure, uint32_t zero, bool matched_main) {
    if (!departure_ms_) return;
    const bool matched=matched_main && side==-1 && departure_ms_==main_departure &&
        zero>=aid_end_ms_ && time>zero && time-departure_ms_<=1500;
    departure_ms_=0;
    if (!matched || !(magnitude>=0 && magnitude<std::fabs(terminal_deg_))) return;
    const float delta=lateral_energy::potential(geometry,terminal_deg_)-lateral_energy::potential(geometry,magnitude);
    if (std::isfinite(delta) && delta>0) {
      credit_.missing_j=std::fmin(credit_.previous_work_j,delta);
      credit_.peak_ms=time;
    }
  }
  const Credit* recent(uint32_t now) const {
    return credit_.peak_ms && now>=credit_.peak_ms && now-credit_.peak_ms<=3000 ? &credit_ : nullptr;
  }
 private:
  uint32_t departure_ms_=0,aid_end_ms_=0;
  float terminal_deg_=NAN;
  Credit credit_;
};
#endif
inline uint16_t boundWidth(uint16_t baseline,uint16_t candidate,uint16_t envelope,uint16_t reserve) {
  const uint16_t room=envelope>reserve ? envelope-reserve : 0;
  const uint16_t limited=candidate<room ? candidate : room;
  return baseline>limited ? baseline : limited;
}
}

#if WALKING_TURN_OBSERVER
#include "gait_turn_observer.h"

namespace gait_turn_energy {
#if WALKING_EVENT_ENERGY
// A complete mechanical ZERO-to-same-ZERO rotation cancels reversible rocking.
// swing_deg is just the first half of that cycle, when today's foot last swung.
struct YawCycle {float cycle_deg=NAN,previous_deg=NAN,swing_deg=NAN;};

class YawAtZero {
 public:
  void reset() { *this=YawAtZero{}; }
  YawCycle crossing(int side,uint32_t decision_ms,float heading_deg) {
    YawCycle out;
    if ((side!=1 && side!=-1) || !std::isfinite(heading_deg)) { reset(); return out; }
    if (side==last_side_ && decision_ms==last_ms_) return out;
    if (last_side_ && (side!=-last_side_ || !gait_turn::detail::halfDurationValid(last_ms_,decision_ms)))
      reset();
    if (std::isfinite(older_heading_)) {
      out.cycle_deg=heading_deg-older_heading_;
      out.swing_deg=last_heading_-older_heading_;
      out.previous_deg=last_cycle_[side>0];
      last_cycle_[side>0]=out.cycle_deg;
    }
    older_heading_=last_heading_;last_heading_=heading_deg;
    last_side_=side;last_ms_=decision_ms;
    return out;
  }
 private:
  float older_heading_=NAN,last_heading_=NAN,last_cycle_[2]={NAN,NAN};
  int last_side_=0;
  uint32_t last_ms_=0;
};

// Only trim the leg whose last swing contributed more to persistent rotation.
// Both direction and attribution are measured. No mirrored wheel-to-yaw fit.
inline float yawExcessDeg(const YawCycle& y) {
  if (!std::isfinite(y.cycle_deg) || !std::isfinite(y.previous_deg) ||
      !std::isfinite(y.swing_deg)) return 0;
  const float dir=y.cycle_deg>=0?1.f:-1.f;
  const float own=dir*y.swing_deg,opposite=dir*(y.cycle_deg-y.swing_deg);
  if (!(own>0 && own>opposite)) return 0;
  return std::fmax(0.f,std::fmin(std::fabs(y.cycle_deg),dir*y.previous_deg)-gait_turn::minimum_yaw_deg);
}
// Conservative first trial, approximately a quarter of the observed strong
// swing peak-energy/yaw scale. This is not an identified steering gain.
constexpr float kYawWorkJPerDeg=6.e-6f;
constexpr float kYawMaxWorkFraction=.10f;
inline float yawWork(const YawCycle& y,float room_j) {
  return room_j>0 ? -std::fmin(room_j,kYawWorkJPerDeg*yawExcessDeg(y)) : 0;
}

constexpr float kFootWorkGainJPerDeg=30.6e-6f;
constexpr float kLeftReturnDegPerJ=2081.887f;
constexpr float kLeftPlacementGain=.25f/kLeftReturnDegPerJ;
constexpr float kLeftPeakGain=.5788042f; // Change in body peak energy per joule of left-swing wheel work.
constexpr float kLeftPlacementMaxJ=382.e-6f;
inline float returnFootTarget(int side) {return side>0 ? 1.f : 2.9f;}

inline float excursionLimit(int side) {return side>0?2.5f:5.f;}
struct FootPrediction {float angle_deg=NAN,requested_j=0,change_j=0;};
inline FootPrediction footWork(int side,float previous_deg,float previous_rate_dps,float previous_work_j,
                               float rate_dps,float base_work_j,float previous_apex_deg) {
  FootPrediction out;
  if ((side!=1 && side!=-1) || !std::isfinite(previous_deg) ||
      !(base_work_j>0 && base_work_j<= (side>0?kLeftPlacementMaxJ:380.e-6f))) return out;
  const float min_rate=side>0?1.99f:5.38f, max_rate=side>0?54.6f:45.1f;
  if (!(rate_dps>=min_rate && rate_dps<=max_rate)) return out;
  out.angle_deg=previous_deg;
  if (side>0) {
    if (!(previous_rate_dps>=min_rate && previous_rate_dps<=max_rate &&
          previous_work_j>=0 && previous_work_j<=kLeftPlacementMaxJ)) return {};
    // Difference model fitted on earlier walks; work inputs in joules here.
    out.angle_deg+=.006688f*(rate_dps-previous_rate_dps)+kLeftReturnDegPerJ*(base_work_j-previous_work_j);
  }
  const float limit=.25f*base_work_j;
  const float error=returnFootTarget(side)-out.angle_deg;
  const float beyond_noise=std::copysign(std::fmax(0.f,std::fabs(error)-(side>0?.2f:.5f)),error);
  out.requested_j=std::fmax(-limit,std::fmin(limit,kFootWorkGainJPerDeg*beyond_noise));
  out.change_j=out.requested_j;
  // A foot that already swung too far and recoiled cannot be diagnosed as
  // under-driven from its small retained angle. Keep the ordinary work there.
  if (out.change_j>0 && !(previous_apex_deg<=excursionLimit(side))) out.change_j=0;
  if (side<0 && out.change_j<0 && !(previous_apex_deg>excursionLimit(side))) out.change_j=0;
  return out;
}

// The angle forecast already includes the work of the guarded body command.
// A matching measured peak supplies its own local work gain and body-energy
// limit. The earlier quarter-error gain remains available without that match.
inline float leftPlacementWork(float predicted_deg,float base_work_j,float work_room_j,
                              float gain=kLeftPlacementGain) {
  if (!std::isfinite(predicted_deg) || !std::isfinite(base_work_j) || !std::isfinite(work_room_j)) return 0;
  const float deficit_deg=returnFootTarget(1)-.2f-predicted_deg;
  return std::max(0.f,std::min({gain*deficit_deg,kLeftPlacementMaxJ-base_work_j,work_room_j}));
}

inline float leftPeakArrival(const lateral_energy::Geometry& geometry,float previous_peak_deg,
                             float previous_work_j,float work_j) {
  if (!(previous_peak_deg>0.f) || !std::isfinite(previous_peak_deg) ||
      !(previous_work_j>0 && previous_work_j<=kLeftPlacementMaxJ) ||
      !(work_j>0 && work_j<=kLeftPlacementMaxJ)) return NAN;
  const float peak_j=lateral_energy::potential(geometry,previous_peak_deg);
  return std::isfinite(peak_j)?std::max(0.f,peak_j+kLeftPeakGain*(work_j-previous_work_j)):NAN;
}

// At + ZERO the left foot swings. At the following - ZERO read that same
// foot's retained angle. The two camera exposures must straddle this event.
class FootAtReturnZero {
 public:
  struct Sample {
    uint32_t ms=0,command_ms=0,end_ms=0,peak_ms=0;
    uint16_t width_ms=0;
    float angle_deg=NAN,rate_dps=NAN,work_j=NAN,apex_deg=NAN,elapsed_work_j=NAN,excursion_deg=NAN;
    bool matchesPeak(uint32_t latest_peak,uint32_t now) const {
      return command_ms && width_ms && end_ms>=command_ms && end_ms-command_ms>=width_ms &&
          end_ms<peak_ms && peak_ms==latest_peak && peak_ms-command_ms<=520 &&
          peak_ms<ms && ms<=now && now-command_ms<=1500;
    }
  };
  void reset() {
    count_=0;head_=0;last_ready_ms_=0;command_side_=0;pending_side_=0;
    samples_[0]={};samples_[1]={};
  }
  void observe(const return_observation_policy::FootFrame& f,uint16_t run) {
    if (!run || f.run_id!=run || !f.timestamp_valid) {count_=0;return;}
    if (count_ && f.frame_ms<=frames_[head_].ms) return;
    const bool valid=f.frame_valid && f.zero_ready &&
        f.left_detected && f.right_detected && f.left_range_ok && f.right_range_ok &&
        std::isfinite(f.left_deg) && std::isfinite(f.right_deg) &&
        f.ready_ms>=f.frame_ms && f.ready_ms-f.frame_ms<=75;
    head_=(head_+1)%kFrames;
    auto& entry=frames_[head_];
    entry.run=run;entry.ms=f.frame_ms;entry.left=valid?f.left_deg:NAN;entry.right=valid?f.right_deg:NAN;
    last_ready_ms_=f.ready_ms;
    if (count_<kFrames) ++count_;
    if (pending_side_ && f.frame_ms>=samples_[pending_side_>0].ms) {
      auto& s=samples_[pending_side_>0];
      s.angle_deg=angleAt(pending_side_,s.ms);
      if (std::isfinite(s.angle_deg)) s.excursion_deg=observedExcursion(pending_side_,s);
      pending_side_=0;
    }
  }
  bool fresh(uint16_t run,uint32_t now) const {
    const auto& f=frames_[head_];
    return count_ && run && f.run==run && now>=f.ms && now-f.ms<=75 && std::isfinite(f.left);
  }
  // Physical crossing, including a coasting/guarded half. Never reuse the
  // observation belonging to an older cycle if this crossing has no match.
  void crossing(int side,uint32_t zero,uint32_t opposite_peak) {
    const int receiving=-side;
    auto& s=samples_[receiving>0];
    s={};pending_side_=0;
    if (command_side_==receiving && command_ms_<opposite_peak && opposite_peak<zero &&
        zero-command_ms_<=1500) {
      s.ms=zero;s.command_ms=command_ms_;s.end_ms=command_end_ms_;s.peak_ms=opposite_peak;s.width_ms=command_width_ms_;
      s.rate_dps=command_rate_;s.work_j=command_work_;s.elapsed_work_j=command_elapsed_work_;
      s.apex_deg=angleAt(receiving,opposite_peak);
      if (count_ && frames_[head_].ms>=zero) {
        s.angle_deg=angleAt(receiving,zero);
        if (std::isfinite(s.angle_deg)) s.excursion_deg=observedExcursion(receiving,s);
      }
      else pending_side_=receiving;
    }
    command_side_=0;
  }
  void commanded(int side,uint32_t zero,float rate,float work,uint16_t width_ms=0) {
    command_side_=side;command_ms_=zero;command_rate_=rate;command_work_=work;command_width_ms_=width_ms;
    command_end_ms_=0;command_elapsed_work_=NAN;
  }
  void completed(int side,uint32_t zero,uint32_t start,uint32_t end,float elapsed_work=NAN) {
    if (command_side_==side && command_ms_==zero && start>=zero && end>=start &&
        command_width_ms_ && end-start>=command_width_ms_) {
      command_end_ms_=end;command_elapsed_work_=elapsed_work;
    }
  }
  void interrupted(int side,uint32_t zero) {
    if (command_side_==side && command_ms_==zero) command_side_=0;
  }
  const Sample& sample(int side) const {return samples_[side>0];}
  // This ZERO has just closed the latest left swing. Already received exposures
  // bound its second-highest angle even while the crossing image is in flight.
  float leftExcursionLowerBound(uint16_t run,uint32_t zero,uint32_t peak,uint32_t now) const {
    const auto& left=sample(1);
    if (!fresh(run,now) || last_ready_ms_>now || left.ms!=zero || !left.matchesPeak(peak,now) ||
        !std::isfinite(left.elapsed_work_j) || peak-left.command_ms<50 ||
        zero-peak<50 || zero-peak>520) return NAN;
    return observedExcursion(1,left);
  }
 private:
  struct Frame {uint16_t run=0;uint32_t ms=0;float left=NAN,right=NAN;};
  float observedExcursion(int side,const Sample& s) const {
    const float start=angleAt(side,s.command_ms);
    if (!std::isfinite(start)) return NAN;
    float high=-INFINITY,second=-INFINITY;
    uint32_t newer=s.ms;
    unsigned valid=0;
    for (unsigned i=0;i<count_;++i) {
      const auto& f=frames_[(head_+kFrames-i)%kFrames];
      if (f.ms<s.command_ms) break;
      const float v=side>0?f.left:f.right;
      if (f.ms>s.ms || !std::isfinite(v)) continue;
      if (newer-f.ms>75) return NAN;
      newer=f.ms;++valid;
      if (v>=high) {second=high;high=v;}
      else if (v>second) second=v;
    }
    return valid>=6 && newer-s.command_ms<=75 ? second-start : NAN;
  }
  float angleAt(int side,uint32_t ms) const {
    const Frame* after=nullptr;
    for (unsigned i=0;i<count_;++i) {
      const auto& f=frames_[(head_+kFrames-i)%kFrames];
      const float angle=side>0?f.left:f.right;
      if (f.ms==ms) return angle;
      if (f.ms<ms) {
        if (!after || after->run!=f.run || after->ms-f.ms>75) return NAN;
        const float end=side>0?after->left:after->right;
        return angle+(end-angle)*float(ms-f.ms)/float(after->ms-f.ms);
      }
      after=&f;
    }
    return NAN;
  }
  static constexpr unsigned kFrames=64;
  Frame frames_[kFrames]{};
  unsigned count_=0,head_=0;
  uint32_t last_ready_ms_=0;
  Sample samples_[2]{};
  int command_side_=0,pending_side_=0;
  uint32_t command_ms_=0,command_end_ms_=0;
  uint16_t command_width_ms_=0;
  float command_rate_=NAN,command_work_=NAN,command_elapsed_work_=NAN;
};
#endif
// With a faster entry than calibrated passive returns, the previous completed
// right swing provides a measured peak reference. Its return to the opposite
// peak is represented by the middle and end of the same observed gait cycle.
inline bool usePreviousStrongPeak(const walking_energy_policy::Input& in) {
  return in.event_energy && in.side==-1 && in.target_deg==8.f &&
      in.rate_dps>walking_energy_policy::passiveCoefficients(-1).rate_max_dps &&
      in.rate_dps<=lateral_energy::workCoefficients(-1,true).rate_max_dps &&
      in.previous_peak_deg>0 && in.previous_peak_deg<in.same_side_peak_deg && in.same_side_peak_deg<in.target_deg;
}

constexpr float kReachWorkJPerDegree=30.6e-6f;
constexpr float kStrongPeakGain=1.0961082f; // Change in peak energy / change in wheel work.
constexpr float kStrongReferenceDeg=6.5f;
#if WALKING_EVENT_ENERGY
struct ExcursionTarget {float foot_deg=NAN,body_deg=NAN,work_j=NAN;};
inline float excursionBody(int side) {return side>0?(1.4f+1.34f)/.58f:(3.6f+4.46f)/1.59f;}
constexpr float kWeakReturnPeakGapDeg=1.f;
constexpr float kLeftExcursionGoalDeg=1.4f;
inline bool earlyLeftReleaseStage(float stage,bool normal_start,float right_tilt,float left_tilt,
                                  const FootAtReturnZero::Sample& left) {
  if (!(stage>=5.5f && stage<=8.f)) return false;
  // The caller still matches this completed left swing to its recorded peak
  // and requires measured deceleration and a positive return-work deficit.
  return stage>kStrongReferenceDeg || (normal_start && std::isfinite(left.excursion_deg) &&
      left.excursion_deg<kLeftExcursionGoalDeg && left_tilt-right_tilt>kWeakReturnPeakGapDeg);
}
// Carry the last strong swing's work into the return when the other foot was
// short. Extra kinetic energy already present at this entry pays part of it.
inline float returnCarryWork(const FootAtReturnZero::Sample& strong,const FootAtReturnZero::Sample& weak,
    uint32_t strong_peak,uint32_t now,float right_tilt,float left_tilt,float speed) {
  const auto c=lateral_energy::workCoefficients(-1,true);
  if (!(strong.matchesPeak(strong_peak,now) && weak.matchesPeak(weak.peak_ms,now) &&
        weak.ms==strong.command_ms && std::isfinite(weak.excursion_deg) &&
        weak.excursion_deg<kLeftExcursionGoalDeg && left_tilt-right_tilt>kWeakReturnPeakGapDeg &&
        strong.elapsed_work_j>0 && strong.elapsed_work_j<=380.e-6f &&
        strong.rate_dps>=c.rate_min_dps && strong.rate_dps<=c.rate_max_dps &&
        speed>=c.rate_min_dps && speed<=c.rate_max_dps)) return 0;
  const float surplus=std::fmax(0.f,.11e-6f*(speed*speed-strong.rate_dps*strong.rate_dps));
  return std::fmax(0.f,strong.elapsed_work_j-surplus/kStrongPeakGain);
}
inline bool excursionCycle(const gait_turn::Result& cycle,uint32_t now,float stage,
    const FootAtReturnZero::Sample& own,const FootAtReturnZero::Sample& other,int side) {
  if (!(stage>=5.5f && stage<=8.f && cycle.end_ms>cycle.start_ms && now>=cycle.end_ms &&
        now-cycle.end_ms<=cycle.end_ms-cycle.start_ms && side!=0)) return false;
  const auto signed_foot=gait_turn::footTurnSign(cycle);
  if (cycle.reason==gait_turn::Reason::Confirmed)
    return signed_foot==1 && cycle.turn_sign==1 && cycle.weak_side==-1;
  if ((cycle.reason!=gait_turn::Reason::Balanced && cycle.reason!=gait_turn::Reason::NoTurn &&
       cycle.reason!=gait_turn::Reason::Pending) || signed_foot<0 || cycle.turn_sign<0 ||
      !own.command_ms || other.ms!=own.command_ms || !other.matchesPeak(other.peak_ms,now) ||
      !std::isfinite(other.elapsed_work_j) || !std::isfinite(other.excursion_deg)) return false;
  // Both completed swing windows must support the observed right-ahead gait.
  return side>0?other.excursion_deg>=own.excursion_deg:own.excursion_deg>=other.excursion_deg;
}
// One achieved foot excursion per swing, measured relative to its start.
// Each side has a different measured excursion-versus-body-angle relation.
inline ExcursionTarget excursionTarget(const lateral_energy::Geometry& geometry,int side,
    const FootAtReturnZero::Sample& previous,float prior_peak,float stage,float speed,float base_work) {
  if ((side!=1 && side!=-1) || !(prior_peak>0 && stage>0 && stage<=8 && base_work>0) ||
      !std::isfinite(previous.excursion_deg)) return {};
  const bool left=side>0;
  const auto c=lateral_energy::workCoefficients(side,true);
  const float max_work=left?kLeftPlacementMaxJ:380.e-6f;
  if (!(previous.elapsed_work_j>0 && previous.elapsed_work_j<=max_work &&
        previous.rate_dps>=c.rate_min_dps && previous.rate_dps<=c.rate_max_dps &&
        speed>=c.rate_min_dps && speed<=c.rate_max_dps)) return {};
  const float foot=left?kLeftExcursionGoalDeg:3.6f;
  const float body=std::fmin(stage,excursionBody(side));
  // Only the right-swing fit improved with the change in entry kinetic energy.
  const float entry_j=left?0.f:.11e-6f*(speed*speed-previous.rate_dps*previous.rate_dps);
  float height_change=lateral_energy::potential(geometry,body)-lateral_energy::potential(geometry,prior_peak);
  const float foot_error=foot-previous.excursion_deg;
  // If the completed foot disagrees beyond the measured prediction error,
  // hold its achieved peak instead of correcting height in the wrong direction.
  if (std::fabs(foot_error)>(left?.2f:.5f) && height_change*foot_error<0) height_change=0;
  const float missing=height_change-entry_j;
  const float need=std::min(max_work,std::max(0.f,previous.elapsed_work_j+missing/(left?kLeftPeakGain:kStrongPeakGain)));
  // Retain half of a proposed decrease to preserve momentum for the return.
  ExcursionTarget out;
  out.foot_deg=foot;out.body_deg=body;out.work_j=need<base_work?.5f*(base_work+need):need;
  return out;
}
constexpr float kLeftSwingReferenceDeg=3.9f; // Observed lateral body peak associated with left-foot swing.
constexpr float kReachLossSlope=29.4f, kReachLossOffset=116.2f; // deg/s² per degree, and deg/s²
// The passive fit covers the next half degree only. Use it to corroborate
// worsening loss; never extend its deceleration to the rest of the return.
inline float earlyLeftReleaseFloor(const lateral_energy::Geometry& geometry,const gait_turn::Result& cycle,
    const FootAtReturnZero::Sample& left,uint32_t left_peak_ms,uint32_t departure_ms,uint32_t now,
    float left_peak_deg,float reach_deg,float observed_decel,float distance,float speed) {
  const auto coeff=walking_energy_policy::passiveCoefficients(1);
  if (cycle.reason!=gait_turn::Reason::Confirmed || cycle.weak_side!=-1 || cycle.turn_sign!=1 ||
      gait_turn::footTurnSign(cycle)!=1 || !cycle.start_ms || cycle.end_ms<=cycle.start_ms ||
      !(cycle.mid_ms<left_peak_ms && left_peak_ms<=cycle.end_ms && cycle.end_ms<departure_ms &&
        departure_ms<now && now-cycle.end_ms<=cycle.end_ms-cycle.start_ms) ||
      !left.matchesPeak(left_peak_ms,now) || !(left_peak_deg>0 && left_peak_deg<kLeftSwingReferenceDeg) ||
      !(left.rate_dps>0 && std::isfinite(left.rate_dps) && distance>=1.45f && distance<=6.15f &&
        speed>=20.75f && speed<=30.6f && reach_deg>=1.f && reach_deg<=8.f && observed_decel>0 &&
        kReachLossSlope*reach_deg-kReachLossOffset>observed_decel))
    return 0;
  const float k=coeff.omega2_j*lateral_energy::kRadPerDeg*lateral_energy::kRadPerDeg;
  const float missing_height=lateral_energy::potential(geometry,kLeftSwingReferenceDeg)-
                             lateral_energy::potential(geometry,left_peak_deg);
  const float reference=std::fmin(k*coeff.rate_max_dps*coeff.rate_max_dps,k*left.rate_dps*left.rate_dps+missing_height);
  // A negative signed coast margin includes the work to reach the centre.
  return std::fmax(0.f,reference-k*(speed*speed-2.f*observed_decel*distance));
}
constexpr float kTransferWorkFraction=.25f;
constexpr float kTransferReferenceDeg=7.f; // Allow 0.5 degree of forecast error above 6.5.
// Reduce the strong right swing only. Unused time is already carried to the
// following left main by the adjacent-half ledger when the right pulse finishes.
struct RightWorkTransfer {
  uint32_t cycle_end_ms=0;
  float applied_j=0.f;
  float request(const lateral_energy::Geometry& geometry,const gait_turn::Result& cycle,
                const FootAtReturnZero::Sample& right,uint32_t right_peak_ms,uint32_t now,
                float right_peak_deg,float original_work_j,float current_work_j) const {
    if (cycle.reason!=gait_turn::Reason::Confirmed || cycle.turn_sign!=1 || cycle.weak_side!=-1 ||
        gait_turn::footTurnSign(cycle)!=1 || !cycle.start_ms || cycle.end_ms<=cycle.start_ms ||
        now<cycle.end_ms || now-cycle.end_ms>cycle.end_ms-cycle.start_ms || cycle_end_ms==cycle.end_ms ||
        !right.matchesPeak(right_peak_ms,now) || !(right.apex_deg>excursionLimit(-1)) ||
        !(right.work_j>0 && right.work_j<=380.e-6f && current_work_j>0 &&
          original_work_j>=current_work_j && original_work_j<=380.e-6f) ||
        !(right_peak_deg>kTransferReferenceDeg)) return 0;
    const float observed_room=(lateral_energy::potential(geometry,right_peak_deg)-
        lateral_energy::potential(geometry,kTransferReferenceDeg))/kStrongPeakGain;
    // The preceding right peak and this command must both have excess energy.
    const float room=observed_room+std::fmin(0.f,current_work_j-right.work_j);
    if (!(room>0)) return 0;
    const float carry=cycle.start_ms==cycle_end_ms ? applied_j : 0.f;
    const float increment=kTransferWorkFraction*kReachWorkJPerDegree*
        (cycle.aligned_reach_right_minus_left_deg-gait_turn::minimum_reach_difference_deg);
    return std::min({carry+increment,kTransferWorkFraction*original_work_j,
                     original_work_j-current_work_j+room});
  }
  // Only a realized reduction can become the starting value for the next
  // completed cycle; unmet requests cannot accumulate at an actuator bound.
  void completed(uint32_t end,float reduction_j) {cycle_end_ms=end;applied_j=reduction_j;}
};
// Translate the last right peak's energy above the reference into unused
// time that can be lent. Its work and width refer to the same right command.
inline uint16_t rightSurplusCredit(const lateral_energy::Geometry& geometry,const FootAtReturnZero::Sample& right,
                                   uint32_t zero,uint32_t peak,float peak_deg,uint16_t unused_ms) {
  if (!unused_ms || right.ms!=zero || !right.matchesPeak(peak,zero) ||
      !(right.work_j>0 && right.work_j<=380.e-6f) || !(peak_deg>kStrongReferenceDeg)) return 0;
  const float surplus=lateral_energy::potential(geometry,peak_deg)-lateral_energy::potential(geometry,kStrongReferenceDeg);
  if (!(surplus>0)) return 0;
  return static_cast<uint16_t>(std::fmin(unused_ms,surplus*right.width_ms/(kStrongPeakGain*right.work_j)));
}
#endif

// Two observed fast negative ZERO approaches bracket this part of the six-run
// fit. The shortest admissible phase at each speed is interpolated in omega².
constexpr float kPhaseSlowDps=34.6605f, kPhaseFastDps=43.3706f;
constexpr uint16_t kPhaseShortMs=130, kPhaseLongMs=159;
constexpr float kPhaseMinChargeMas=4.08998f;
constexpr float kPhaseOverpredictionJ=65.328e-6f; // 90th percentile, held-out runs in the training set.
inline float rightPhaseArrival(const walking_energy_policy::Input& in,
                               const walking_energy_policy::Decision& pulse,uint32_t phase_ms) {
  if (!in.event_energy || in.side!=-1 || in.target_deg!=8.f ||
      !(in.rate_dps>=kPhaseSlowDps && in.rate_dps<=kPhaseFastDps) ||
      phase_ms<kPhaseShortMs || phase_ms>kPhaseLongMs || !pulse.valid || pulse.coast ||
      !pulse.work_rate_supported || !pulse.charge_supported || !(pulse.q_mas>=kPhaseMinChargeMas) ||
      !(pulse.predicted_work_j>0)) return NAN;
  const float speed2=in.rate_dps*in.rate_dps;
  const float speed_fraction=(speed2-kPhaseSlowDps*kPhaseSlowDps)/
      (kPhaseFastDps*kPhaseFastDps-kPhaseSlowDps*kPhaseSlowDps);
  const float fit_ms=std::fmax(static_cast<float>(phase_ms),
      kPhaseShortMs+(kPhaseLongMs-kPhaseShortMs)*speed_fraction);
  const float residual_j=(266.2395f-2.166733f*fit_ms+.1066331f*speed2)*1.e-6f;
  return pulse.available_j+pulse.predicted_work_j+residual_j;
}

// Compute a new arrival-energy request from the work that the guarded pulse
// can actually add. Both bounds use U(6.5 degrees), one on the last observed
// peak and one on the predicted arrival. Neither assumes next contact is known.
inline float balancedStrongTarget(const walking_energy_policy::Input& in,const gait_turn::Result& cycle,
                                  const walking_energy_policy::Decision& base,const lateral_energy::Geometry& geometry) {
  if (!in.event_energy || in.side!=-1 || !(in.target_deg>kStrongReferenceDeg && in.target_deg<=8.f) ||
      !std::isfinite(in.same_side_peak_deg) ||
      !(in.previous_peak_deg>0 && in.previous_peak_deg<in.same_side_peak_deg && in.same_side_peak_deg>kStrongReferenceDeg) ||
      !base.valid || !base.work_rate_supported || !base.charge_supported || !(base.predicted_work_j>0) ||
      !(cycle.aligned_reach_right_minus_left_deg>0)) return NAN;
  const float floor_j=lateral_energy::potential(geometry,kStrongReferenceDeg);
  const float observed_margin=(lateral_energy::potential(geometry,in.same_side_peak_deg)-floor_j)/kStrongPeakGain;
  const float reach_work=kReachWorkJPerDegree*cycle.aligned_reach_right_minus_left_deg;
  const float arrival=base.available_j+base.predicted_work_j;
  const float target=std::fmax(floor_j,arrival-std::fmin(reach_work,observed_margin));
  return target<arrival && target<base.target_j ? target : NAN;
}
// One-step identification trial on the observed right-foot/negative-yaw pattern.
// 0.20 deg is the size of the project's earlier side-target response trial.
// Matched historical commands were compared at differences of at least 5 ms.
// Stay inside that step and at most 10% of the already-guarded pulse time.
constexpr float equivalent_target_step_deg = .20f;
inline uint16_t widthStep(uint16_t baseline_ms) {
  const uint16_t tenth = baseline_ms / 10;
  return tenth < 5 ? tenth : 5;
}

inline float adjustment(const gait_turn::Status& state, int side, uint32_t now,
                        const walking_return_energy::Input& in,
                        const walking_return_energy::Decision& base,
                        const lateral_energy::Geometry& geometry,
                        const lateral_energy::CurrentTable& current) {
  const auto& cycle = state.latest;
  if (in.event_energy || !state.enabled || cycle.reason != gait_turn::Reason::Confirmed || cycle.weak_side != 1 ||
      cycle.turn_sign != -1 || cycle.end_ms <= cycle.start_ms || now < cycle.end_ms ||
      now-cycle.end_ms > cycle.end_ms-cycle.start_ms || (side != -1 && side != 1) ||
      in.side != side || !base.valid || !base.selected || base.coast || !base.width_ms ||
      !base.work_rate_supported || !base.charge_supported ||
      !(base.request_j > 0 && base.predicted_work_j > 0) ||
      !(in.target_deg > equivalent_target_step_deg && in.target_deg <= 8.f) ||
      !std::isfinite(in.same_side_peak_deg)) return 0;
  // On the positive half only reduce stimulation if the previously observed
  // positive body peak already met its current target and the full request was covered.
  if (side == 1 && (!base.passive_rate_supported || in.same_side_peak_deg < in.target_deg ||
                   base.unmet_j > walking_energy_policy_v15::kEnergyRoundoffJ)) return 0;
  if (!(cycle.left_swing_deg > cycle.right_swing_deg && cycle.right_swing_deg >= 0)) return 0;
  const float asymmetry = std::isfinite(cycle.paired_swing_asymmetry) ? cycle.paired_swing_asymmetry :
      (cycle.left_swing_deg-cycle.right_swing_deg)/(cycle.left_swing_deg+cycle.right_swing_deg);
  if (!(asymmetry > 0 && asymmetry <= 1)) return 0;
  const float delta_u = lateral_energy::potential(geometry, in.target_deg - side*equivalent_target_step_deg)
                      - lateral_energy::potential(geometry, in.target_deg);
  if (!std::isfinite(delta_u) || side*delta_u >= 0) return 0;
  const uint16_t step = widthStep(base.width_ms);
  if (!step) return 0;
  const uint16_t edge = side > 0 ? base.width_ms-step :
      static_cast<uint16_t>(std::fmin(in.cap_ms, base.width_ms+step));
  const float q = lateral_energy::charge(current, edge, in.initial_current_ma, in.goal_current_ma);
  const float edge_work = lateral_energy::work(lateral_energy::coefficients(side),
      in.rate_dps*lateral_energy::kRadPerDeg, q);
  const float room = -side * (edge_work - base.predicted_work_j);
  if (!(q >= 0 && std::isfinite(edge_work) && room > 0)) return 0;
  // Anchor the allowed work movement at the command after the wheel guard.
  // An old clipped request may still exceed this whole interval; retain it.
  const float desired = base.predicted_work_j - side*asymmetry*std::fmin(std::fabs(delta_u), room);
  const float request_delta = desired - base.request_j;
  return -side*request_delta > 0 ? request_delta : 0;
}

inline bool admissible(const walking_return_energy::Decision& base,
                       const walking_return_energy::Decision& candidate, float adjustment_j) {
  if (!candidate.valid || !candidate.selected || candidate.coast || !candidate.width_ms ||
      !candidate.work_rate_supported || !candidate.charge_supported ||
      !(candidate.request_j > 0) || candidate.unmet_j > walking_energy_policy_v15::kEnergyRoundoffJ)
    return false;
  const float difference = candidate.predicted_work_j-base.predicted_work_j;
  const int change_ms = static_cast<int>(candidate.width_ms) - base.width_ms;
  return difference*adjustment_j > 0 &&
         (candidate.width_ms > base.width_ms) == (adjustment_j > 0) &&
         change_ms != 0 && std::abs(change_ms) <= widthStep(base.width_ms);
}
} // namespace gait_turn_energy
#endif
