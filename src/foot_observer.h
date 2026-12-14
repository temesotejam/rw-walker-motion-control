#pragma once
#if GRID_LINE_TRIAL
#include "walking/grid_line.h"
#endif
#include "camera_coexistence.h"
#include "run_control_worker.h"
#include "psram_string.h"
#include "foot_calibration.h"
#include "white_marker_tracker.h"
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
#include "foot_fast_policy.h"
#endif
#if defined(FOOT_ROW_OVERLAP_V24) && FOOT_ROW_OVERLAP_V24
#include "camera_row_overlap.h"
#endif
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
#include "foot_image_rows.h"
#endif
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
#include "foot_image_rows.h"
#include "foot_fast_policy.h"
#endif
#if defined(FOOT_SUPPORT_ASSIST) && FOOT_SUPPORT_ASSIST
#include "foot_motion_prediction.h"
#endif
#if defined(CAD_SUPPORT_SHADOW) && CAD_SUPPORT_SHADOW
#include "../analysis/cad-shadow/foot_pose_prediction.h"
#endif

struct FootFrame {
#if GRID_LINE_TRIAL
  grid_line::View grid;
  uint32_t grid_us=0, grid_ready_age_us=0; // processing cost and exposure-to-result latency
#endif
  uint64_t frame_us = 0, delivered_us = 0;
  uint64_t control_observed_us = 0; // zero: unavailable
  int64_t log_time_us = -1, measurement_time_us = -1;
  uint32_t sequence = 0, imu_sample_us = 0, processing_us = 0;
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
  uint64_t ready_us=0,released_us=0;
  uint32_t capture_wait_us=0,row_copy_us=0,recognition_us=0;
  bool row_cache_used=false;
#if defined(FOOT_ROW_OVERLAP_V24) && FOOT_ROW_OVERLAP_V24
  uint32_t upper_prepare_us=0;
  bool upper_overlap_used=false;
#endif
#endif
  uint16_t run_id = 0;
  uint8_t state_id = 0, led_state = 0, sync_event_id = 0;
  bool timestamp_valid = false, frame_valid = false, zero_ready = false;
  bool right_valid = false, left_valid = false, right_in_range = false, left_in_range = false;
  float right_x = NAN, left_x = NAN, right_deg = NAN, left_deg = NAN;
  float right_contrast = 0, left_contrast = 0;
  float right_scan_y = NAN, left_scan_y = NAN, right_weight = 0, left_weight = 0;
  MarkerDetectionReason right_reason = MarkerDetectionReason::NoFrame;
  MarkerDetectionReason left_reason = MarkerDetectionReason::NoFrame;
  uint8_t right_templates = 0, left_templates = 0;
  uint8_t right_candidates = 0, left_candidates = 0;
  float right_ambiguity = 0, left_ambiguity = 0;
  FootZeroReason zero_reason = FootZeroReason::Waiting;
#if defined(FOOT_SUPPORT_ASSIST) && FOOT_SUPPORT_ASSIST
  foot_phase_prediction::Projection pose_projection;
#if defined(FOOT_SUPPORT_LOCAL) && FOOT_SUPPORT_LOCAL
  foot_local_prediction::Projection local_projection;
  uint32_t local_compute_us=0;
#endif
  uint32_t pose_compute_us=0;
#endif
#if defined(CAD_SUPPORT_SHADOW) && CAD_SUPPORT_SHADOW
  foot_pose_prediction::Result cad_prediction;
  float cad_switch_positive=NAN,cad_switch_negative=NAN;
  float cad_body_fore_aft_raw=NAN;
  uint32_t cad_compute_us=0;
  bool cad_geometry_valid=false;
#endif
};
struct FootSnapshot {
  FootFrame latest;
#if GRID_LINE_TRIAL
  // Cumulative microseconds, modulo 2^32. Compare adjacent USB reports.
  grid_line::Observation grid;
  uint32_t grid_frames=0,grid_found=0,grid_feet=0,grid_staged=0;
  uint32_t grid_long_gaps=0,grid_max_gap_us=0,grid_stale_gaps=0;
  uint32_t grid_copy_sum=0,grid_time_sum=0,grid_ready_sum=0;
#endif
  bool available = false, zero_ready = false, recording = false, overflow = false;
  uint32_t count = 0, frame_failures = 0, zero_samples = 0;
  uint32_t captured_frames = 0, right_marker_failures = 0, left_marker_failures = 0;
  uint32_t processing_max_us = 0;
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
  uint32_t recognition_max_us=0,row_copy_max_us=0;
  bool row_cache_ready=false,row_cache_internal=false,hot_scratch_internal=false;
#if defined(FOOT_ROW_OVERLAP_V24) && FOOT_ROW_OVERLAP_V24
  uint32_t upper_attempts=0,upper_hits=0,upper_misses=0;
#endif
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  // Latest admission/timing and boot counters only; FootFrame archive is unchanged.
  uint32_t lower_attempts=0,lower_hits=0,lower_misses=0,lower_prepare_us=0;
  bool lower_overlap_used=false;
  uint8_t lower_templates_before_delivery=0;
#endif
#endif
  float right_zero = appcfg::kFootAngleAZeroXPx, left_zero = appcfg::kFootAngleBZeroXPx;
  float fps = 0;
  FootZeroReason zero_reason = FootZeroReason::Waiting;
  bool preview_available = false;
};
struct FootPreviewInfo {
  FootFrame frame;
  MekfAttitudeSnapshot mekf_attitude;
  bool imu_ok = false;
  WhiteMarkerObservation right, left;
  float right_zero = 0, left_zero = 0;
  uint32_t zero_samples = 0;
};
class FootObserver {
 public:
  // Core1/priority3 did not reduce measured receipt latency (2026-11-17).
  // Retain the measured Core0 worker placement for the walking trial.
  static constexpr int kTaskCore=0,kTaskPriority=1;
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
  static constexpr uint32_t kCapacity = foot_fast_policy::kArchiveCapacity;
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  static constexpr size_t kRowScratchBytes = foot_image_rows::kUpperBytes > foot_image_rows::kLowerBytes
      ? foot_image_rows::kUpperBytes : foot_image_rows::kLowerBytes;
  static_assert(kRowScratchBytes <= foot_image_rows::kRequiredBytes, "Full row buffer must also hold lane scratch");
#else
  static constexpr size_t kRowScratchBytes = foot_image_rows::kRequiredBytes;
#endif
#else
  static constexpr uint32_t kCapacity = 768; // 40 s * 15 Hz, with margin
#endif
  static constexpr uint32_t kPreviewWidth = 160, kPreviewHeight = 120;
  static constexpr uint32_t kPreviewBytes = kPreviewWidth * kPreviewHeight;
#if defined(FOOT_NATIVE_SKIP_V25) && FOOT_NATIVE_SKIP_V25
  // Preview dimensions are logical; its raw source is never mislabeled QVGA.
  static constexpr uint32_t kRawSourceWidth=foot_image_rows::kRawFrameWidth;
  static constexpr uint32_t kRawSourceHeight=foot_image_rows::kRawFrameHeight;
  static constexpr int kRawSourceYOrigin=foot_image_rows::kRawYOrigin;
#endif
  bool begin(OneShotCamera& camera, RunControlWorker& control);
  void beginRun(uint16_t id, uint64_t log_epoch_us);
  void finishRun();
  void clearRun();
  void setExportQuiet(bool enabled);
  bool exportParked() const;
  uint32_t exportRowBytesReleased() const;
  FootSnapshot snapshot() const;
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
  FootLatencyHistogram latencySnapshot() const;
#endif
  void recordControlObservation(uint16_t run_id, uint32_t sequence, uint64_t observed_us);
  CameraOneShotSnapshot cameraSnapshot() const { return camera_ ? camera_->snapshot() : CameraOneShotSnapshot{}; }
  void appendMetadata(PsramString& json) const; // sealed, export worker only
  bool copyPreview(uint8_t* out, FootPreviewInfo& info) const;
 private:
  static void entry(void* ptr) { static_cast<FootObserver*>(ptr)->loop(); }
  void loop();
  void publishPreview(const uint8_t* gray, const FootPreviewInfo& info, bool run_active,bool thumbnail=false);
  OneShotCamera* camera_ = nullptr;
  RunControlWorker* control_ = nullptr;
  TaskHandle_t task_ = nullptr;
  FootFrame* frames_ = nullptr;
  FootZero zero_;
  WhiteMarker1DTracker right_{0}, left_{1};
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  FootSnapshot status_;
  bool export_quiet_requested_ = false, export_parked_ = false;
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
  FootLatencyHistogram latency_;
#endif
  uint32_t control_observation_attempts_ = 0, control_observation_unmatched_ = 0;
  uint16_t recording_run_id_ = 0;
  uint64_t log_epoch_us_ = 0;
  uint8_t* preview_ = nullptr;
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
  bool bindRowStorage(bool internal);
  void preferRowStorage(bool internal, uint32_t now_ms);
  uint8_t* row_storage_=nullptr;
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  uint8_t* full_rows_=nullptr; // Permanent full-frame row fallback in PSRAM.
#endif
  bool row_storage_lent_=false;
  uint32_t row_retry_ms_=0;
  uint8_t* preview_staging_=nullptr;
  foot_image_rows::RowCache row_cache_{nullptr,0};
#endif
  SemaphoreHandle_t preview_mutex_ = nullptr;
  FootPreviewInfo preview_info_;
#if defined(FOOT_ROW_OVERLAP_V24) && FOOT_ROW_OVERLAP_V24
  static void prepareUpper(const foot_image_rows::GrayRowView&,uint64_t,uint32_t,void*);
  WhiteMarker1DTracker::PreparedFeatures upper_features_;
  uint8_t* upper_storage_=nullptr;
  uint64_t upper_frame_us_=0;
  uint32_t upper_attempts_=0;
#endif
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  static void prepareLower(const foot_image_rows::GrayRowView&,uint64_t,uint32_t,int,void*);
  // The incremental contrast/candidate workspace must outlive callbacks and
  // resides in this observer, never as a persistent worker-stack local.
  WhiteMarker1DTracker::PreparedScan lower_scan_;
  uint8_t* lower_storage_=nullptr;
  uint64_t lower_frame_us_=0;
  uint32_t lower_attempts_=0,lower_prepare_us_=0;
#if defined(FOOT_COPY_DELTA_V27) && FOOT_COPY_DELTA_V27
  foot_image_rows::LowerRowCache lower_scratch_;
#endif
#endif
};
