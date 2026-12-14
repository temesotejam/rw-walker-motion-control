#pragma once

#include <stdint.h>

namespace appcfg {

static constexpr int kFrameWidth = 320;
static constexpr int kFrameHeight = 240;
static constexpr int kCameraFpsTarget = 15;

static constexpr int kMarkerAId = 0;
static constexpr int kMarkerBId = 1;

// Sparse-line candidates across the complete bounded vertical search.
// Upper lane = A, lower lane = B.
static constexpr int kWhiteMarkerRowCount = 5;
static constexpr int kWhiteReferenceRowCount = 3;

static constexpr int kWhiteMarkerARows[kWhiteMarkerRowCount] =
    {58, 62, 66, 70, 74};
static constexpr int kWhiteReferenceARows[kWhiteReferenceRowCount] =
    {38, 42, 46};
static constexpr int kWhiteMarkerACenterY = 66;

static constexpr int kWhiteMarkerBRows[kWhiteMarkerRowCount] =
    {152, 156, 160, 164, 168};
static constexpr int kWhiteReferenceBRows[kWhiteReferenceRowCount] =
    {182, 186, 190};
static constexpr int kWhiteMarkerBCenterY = 160;

#if GRID_LINE_TRIAL
static constexpr char kWhiteDetectorRevision[] = "sparse_rows_45_foot_shape_v6";
#else
static constexpr char kWhiteDetectorRevision[] = "sparse_rows_identity_v3";
#endif
static constexpr int kWhiteSearchRadiusYPx = 32;
static constexpr int kWhiteSearchStepYPx = 4;
static constexpr int kWhiteMaxTemplates =
    1 + 2 * kWhiteSearchRadiusYPx / kWhiteSearchStepYPx;
static_assert(kWhiteSearchRadiusYPx % kWhiteSearchStepYPx == 0, "Complete vertical search");
#if defined(FOOT_SPEED_V22) && FOOT_SPEED_V22
constexpr bool evenlySpaced(const int* rows,int count) {
    return count<2 || (rows[count-1]-rows[count-2]==kWhiteSearchStepYPx && evenlySpaced(rows,count-1));
}
static_assert(evenlySpaced(kWhiteMarkerARows,5) && evenlySpaced(kWhiteMarkerBRows,5) &&
              evenlySpaced(kWhiteReferenceARows,3) && evenlySpaced(kWhiteReferenceBRows,3),
              "Rolling contrast requires consecutive template sample rows");
#endif
static_assert(kWhiteReferenceARows[0] - kWhiteSearchRadiusYPx >= 0, "Upper reference in frame");
static_assert(kWhiteReferenceBRows[kWhiteReferenceRowCount - 1] + kWhiteSearchRadiusYPx < kFrameHeight,
              "Lower reference in frame");
static_assert(kWhiteMarkerARows[kWhiteMarkerRowCount - 1] + kWhiteSearchRadiusYPx <
                  kWhiteMarkerBRows[0] - kWhiteSearchRadiusYPx,
              "Right and left marker search rows must not overlap");

static constexpr float kWhitePeakMinContrast = 55.0f;
static constexpr float kWhiteCentroidBaseline = 35.0f;
static constexpr float kWhiteMinWeightSum = 150.0f;
static constexpr int kWhiteCentroidHalfWindowPx = 35;
#if GRID_LINE_TRIAL
// All eight 45 degree calibration frames have markers at least 29 px wide.
static constexpr int kWhiteMinWidthPx = 12;
#else
static constexpr int kWhiteMinWidthPx = 4;
#endif
static constexpr int kWhiteMaxWidthPx = 72;
static constexpr int kWhiteMaxCandidates = 24;
static constexpr float kWhiteAmbiguousRatio = 0.82f;
static constexpr float kWhiteMaxTrackStepXPx = 80.0f;
static constexpr float kWhiteMaxTrackStepYPx = 32.0f;
static constexpr uint32_t kWhiteTrackMemoryUs = 500000;
static constexpr uint8_t kWhiteReacquireFrames = 3;
// Confirm a displaced candidate if both independent quality measures collapse.
// A brightness change at the same location, or a strong displaced marker, is
// still accepted immediately. This does not impose an angle/support boundary.
static constexpr float kWhiteWeakContrastRatio = 0.5f;
static constexpr float kWhiteWeakWeightRatio = 0.1f;
static constexpr float kWhiteWeakXStepPx = kWhiteMaxTrackStepXPx * 0.25f;
static constexpr float kWhiteWeakYStepPx = kWhiteMaxTrackStepYPx * 0.5f;

// 2026-12-12: 45 degree mount, exchanged feet below the ankles.
// Provisional common scale from CAD and four VGA photos. 6 deg ~= 45 logical
// pixels. Each live zero is measured at boot. Marker X decreases forward.
static constexpr float kFootAngleAZeroXPx = 295.f;
static constexpr float kFootAngleBZeroXPx = 295.f;
static constexpr float kFootCalibrationBodySpanDeg = 6.f;
static constexpr float kFootAngleADegPerPx = 6.f / 45.f;
static constexpr float kFootAngleBDegPerPx = kFootAngleADegPerPx;
static constexpr float kFootAngleAMinCalXPx = kFootAngleAZeroXPx - 45.f;
static constexpr float kFootAngleAMaxCalXPx = kFootAngleAZeroXPx;
static constexpr float kFootAngleBMinCalXPx = kFootAngleBZeroXPx - 45.f;
static constexpr float kFootAngleBMaxCalXPx = kFootAngleBZeroXPx;
#if GRID_LINE_TRIAL
// Identity check, never clip an angle. The 5 degree stop corresponds to
// 37.5 px. Allow a 6 degree calibrated span plus another 2 degrees.
static constexpr float kMarkerTravelPx = (kFootCalibrationBodySpanDeg + 2.f) / kFootAngleADegPerPx;
#endif

// IMU diagnostics retained to validate body motion independently.
static constexpr float kBodyTiltComplementaryTauS = 0.50f;
static constexpr float kTiltStaticMaxGyroDps = 3.0f;
static constexpr float kTiltStaticAccelNormToleranceG = 0.05f;

// Automatic upright zeroing.
//
// After rotating into the previous IMU frame, gravity points approximately along IMU -Z
// when the body is upright. Upright recognition is intentionally based only
// on IMU gravity direction + stability; marker X is never used to decide
// whether the body is upright.
//
// IMU upright does not establish foot neutrality or marker identity. The
// measured neutral-image neighborhood is a plausibility gate, not the zero
// value: accepted positions are still averaged independently on every boot.
static constexpr float kAutoZeroMaxNominalOffsetXPx = 35.0f;
static constexpr float kAutoZeroMaxSpreadXPx = 4.0f;
// All conditions must remain continuously true before the reference locks.
// MEKF pitch-axis gravity tilt relative to the measured upright reference.
// A stable fore/aft roll offset is permitted during foot zeroing.
static constexpr float kAutoZeroMaxPitchErrorDeg = 5.0f;
static constexpr float kAutoZeroMaxGyroDps = 1.5f;
static constexpr float kAutoZeroAccelNormToleranceG = 0.03f;
static constexpr uint32_t kAutoZeroStableMs = 2000;
static constexpr uint32_t kAutoZeroMinVisionSamples = 15;

static constexpr uint32_t kImuControlPeriodUs = 5000; // 200 Hz
static constexpr uint32_t kTelemetryPeriodMs = 100;   // 10 Hz JSON

} // namespace appcfg
