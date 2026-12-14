#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "walking/step_energy_policy.h"
#if GRID_LINE_TRIAL
#include "walking/grid_shadow.h"
#endif

namespace step_energy_log {
#if GRID_LINE_TRIAL
constexpr unsigned kRevision=3;
#else
constexpr unsigned kRevision=2;
#endif
constexpr uint16_t kRows = 6000;  // 30 seconds at 5 ms, one decision per slot.
constexpr uint16_t kWrites = kRows + 64;  // Includes worker zeros and END_SYNC.

struct Io {
  uint32_t decision_us=0, left_sequence=0, right_sequence=0, request_sequence=0;
  uint32_t applied_sequence=0, applied_boot_us=0;
  int16_t submitted_ma=0, applied_ma=0;
  uint16_t guard_mask=0;
  bool evaluated=false, submit_called=false, submit_ok=false;
#if GRID_LINE_TRIAL
  grid_study::Record shadow;
#endif
};

// RWLOG v56 event rows, revision 2 prefix. Input doubles preserve every bit
// used by the policy. Term snapshots are float32; the signed queued mA is exact.
struct Row {
  double angle_rad, rate_rad_s, yaw_right_rad, encoder_rpm, left_rad, right_rad;
  float elapsed_s, foot_goal_mm, excursion_mm, target_mj, energy_mj, loss_mj, correction_mj;
  float foot_ahead_mm, yaw_mj, work_mj, raw_ma, requested_ma, rpm_room, output_ma;
  uint32_t tick, decision_us;
  int32_t capture_us;
  uint32_t left_sequence, right_sequence, request_sequence, applied_sequence, applied_boot_us;
  int16_t submitted_ma, applied_ma;
  uint16_t bits;
  int8_t swing_side, event;
  float hip_mm_s, pitch_ahead_rad, work_cap_mj, commanded_stroke_work_mj;
#if GRID_LINE_TRIAL
  grid_study::Record shadow;
#endif
};
#if GRID_LINE_TRIAL
static_assert(offsetof(Row, shadow)==160 && sizeof(Row)==184,"RWLOG grid comparison layout");
#else
static_assert(sizeof(Row)==160,"RWLOG original whole-body layout");
#endif
static_assert(offsetof(Row, tick)==104 && offsetof(Row, bits)==140 && offsetof(Row, hip_mm_s)==144,
              "RWLOG whole-body decision layout");

enum WriteKind : uint8_t { CurrentWrite=1, InitializeZero=2, ExpiredBeforeWrite=3, LeaseZero=4,
                           CancelledBeforeWrite=5, SetpointOnly=6 };
struct Write {
  uint32_t sequence, boot_us;
  int16_t ma;
  uint8_t ok, kind;
};
static_assert(sizeof(Write)==12 && offsetof(Write, kind)==11, "RWLOG step I/O layout");

inline Row encode(const step_energy::Sensors& s, const step_energy::Decision& d, const Io& io) {
  const uint16_t bits = (io.guard_mask & 1023u) | (io.evaluated << 10) | (d.valid << 11) |
      (d.torque_limited << 12) | (d.rpm_limited << 13) | (io.submit_called << 14) | (io.submit_ok << 15);
  return {s.angle_rad,s.rate_rad_s,s.yaw_right_rad,s.encoder_rpm,s.left_rad,s.right_rad,
          float(d.elapsed_s),float(d.foot_goal_mm),float(d.excursion_mm),float(d.target_mj),float(d.energy_mj),
          float(d.loss_mj),float(d.correction_mj),float(d.foot_ahead_mm),
#if GRID_LINE_TRIAL
          d.grid_target_rad, // unused yaw_mj slot in v5, tagged by step_energy_grid_v1
#else
          float(d.yaw_mj),
#endif
          float(d.work_mj),
          float(d.raw_ma),float(d.requested_ma),float(d.rpm_room),float(d.output_ma),
          s.tick,io.decision_us,s.capture_us,io.left_sequence,io.right_sequence,io.request_sequence,
          io.applied_sequence,io.applied_boot_us,io.submitted_ma,io.applied_ma,bits,d.swing_side,d.event,
          d.body.hip_mm_s,d.body.pitch_ahead_rad,float(d.work_cap_mj),float(d.commanded_stroke_work_mj),
#if GRID_LINE_TRIAL
          io.shadow,
#endif
          };
}

// Borrow the unused tail of the existing sample allocation. No heap growth,
// copying of the sealed archive, or formatting in either real-time task.
struct Archive {
  static constexpr size_t kBytes = sizeof(Row)*kRows + sizeof(Write)*kWrites;
  uint8_t* rows=nullptr;
  uint8_t* writes=nullptr;
  size_t sample_bytes=0;
  uint32_t epoch=0, sealed_us=0, count=0, dropped=0, write_count=0, write_dropped=0;
  int start_sign=0;
  double initial_left=0., initial_right=0.;
  bool recording=false;

  bool begin(uint8_t* pool, size_t bytes, size_t used, uint32_t start, int sign, double left, double right) {
    if (rows || !pool || bytes < kBytes || used > bytes-kBytes) return false;
    sample_bytes=bytes-kBytes; rows=pool+sample_bytes; writes=rows+sizeof(Row)*kRows;
    epoch=start; start_sign=sign; initial_left=left; initial_right=right; recording=true;
    return true;
  }
  void add(const Row& row) {
    if (!recording) return;
    if (count>=kRows) { ++dropped; return; }
    std::memcpy(rows+count*sizeof(row), &row, sizeof(row)); ++count;
  }
  // The I/O worker supplies the original request time, so a late completion
  // from an earlier run cannot enter this archive. Subtraction handles micros wrap.
  void addWrite(uint32_t request_boot_us, const Write& result) {
    if (!recording || int32_t(request_boot_us-epoch)<0) return;
    if (write_count>=kWrites) { ++write_dropped; return; }
    std::memcpy(writes+write_count*sizeof(result), &result, sizeof(result)); ++write_count;
  }
  void seal(uint32_t now) { if (recording) { sealed_us=now; recording=false; } }
};
}  // namespace step_energy_log
