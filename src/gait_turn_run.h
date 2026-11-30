#pragma once
#if WALKING_TURN_OBSERVER
#include "gait_turn_observer.h"
#include "psram_archive.h"

class PsramString;

// Control-core owner. Sealed export reads the archive after measurement stops.
class GaitTurnRun {
 public:
  void begin(void* (*allocate)(size_t)) { rows_.begin(allocate); }
  void start(bool enabled,uint16_t run_id=0) {
    observer_.reset();
    aligned_start_={};aligning_=enabled;aligned_epoch_=0;run_id_=run_id;
    status_ = {};
    status_.enabled = enabled;
    total_ = stored_ = 0;
  }
  void observeAlignedStart(uint16_t frame_run,uint64_t log_epoch,uint64_t quiet_since,
                           uint64_t image,uint64_t received,bool valid,float left,float right) {
    if (!aligning_ || frame_run!=run_id_ || !log_epoch || aligned_start_.valid() ||
        (aligned_epoch_ && log_epoch!=aligned_epoch_)) return;
    aligned_epoch_=log_epoch;
    const uint64_t since=quiet_since>log_epoch?quiet_since:log_epoch;
    aligned_start_.observe(since,image,received,valid && quiet_since!=0,left,right);
    if (aligned_start_.valid()) observer_.setAlignedStartDifference(aligned_start_.difference());
  }
  void sealAlignedStart() { aligning_=false; }
  const gait_turn::AlignedStart& alignedStart() const {return aligned_start_;}
  void observe(const periodic_foot::Packet& packet) {
    if (status_.enabled) observer_.observe(packet);
  }
  void peak(int side, uint32_t confirmed_ms, float yaw_deg);
  const gait_turn::Status& status() const { return status_; }
  void append(PsramString& json) const;

 private:
  // Thirty seconds at the 125 ms minimum ZERO-to-peak spacing gives at
  // most 120 alternating full cycles. Irregular/repeated peaks also count.
  static constexpr uint16_t capacity = 128;
  PsramArchive<gait_turn::Result, capacity> rows_;
  gait_turn::Observer observer_;
  gait_turn::AlignedStart aligned_start_;
  bool aligning_=false;
  uint16_t run_id_=0;
  uint64_t aligned_epoch_=0;
  gait_turn::Status status_;
  uint16_t stored_ = 0;
  uint32_t total_ = 0;
};
#endif
