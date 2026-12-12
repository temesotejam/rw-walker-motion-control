#pragma once
#include <Arduino.h>
#include "foot_tracking_config.h"
#include "foot_calibration.h"

inline String footCalibrationDiagnosticsJson() {
  String json; json.reserve(1400);
  json = "{\"revision\":\"mount45_feet_swapped_20261212\",\"provisional\":true";
  json += ",\"method\":\"linear_relative_to_per_boot_zero\",\"reference\":\"cad_45deg_four_static_photos\"";
  json += ",\"independent_angular_accuracy_validated\":false,\"feet_swapped_below_ankle\":true";
  json += ",\"right_deg_per_px\":" + String(appcfg::kFootAngleADegPerPx, 9);
  json += ",\"left_deg_per_px\":" + String(appcfg::kFootAngleBDegPerPx, 9);
  for (int side=0; side<2; ++side) {
    json += side==0 ? ",\"right_points\":[" : ",\"left_points\":[";
    const auto* points = side==0 ? foot_calibration::right : foot_calibration::left;
    const size_t count=foot_calibration::count;
    for (size_t i=0; i<count; ++i) {
      if(i) json += ",";
      json += "[" + String(points[i].x, 5) + "," + String(points[i].angle, 6) + "]";
    }
    json += "]";
  }
  json += "}"; return json;
}

// One source for API, image diagnostics and RWLOG range metadata.
inline String footRangeDiagnosticsJson(bool live=false) {
  const auto pair = [](float lo, float hi) { return "[" + String(lo, 4) + "," + String(hi, 4) + "]"; };
  String json; json.reserve(700);
  if(live)return "{\"right_support_x\":"+pair(appcfg::kFootAngleAMinCalXPx,appcfg::kFootAngleAMaxCalXPx)+",\"left_support_x\":"+pair(appcfg::kFootAngleBMinCalXPx,appcfg::kFootAngleBMaxCalXPx)+"}";
  json = "{\"revision\":\"mount45_feet_swapped_20261212\"";
  json += ",\"basis\":\"provisional_cad_four_static_photos\"";
  json += ",\"right_support_x\":" + pair(appcfg::kFootAngleAMinCalXPx, appcfg::kFootAngleAMaxCalXPx);
  json += ",\"left_support_x\":" + pair(appcfg::kFootAngleBMinCalXPx, appcfg::kFootAngleBMaxCalXPx);
  json += ",\"extension_angle_accuracy_validated\":false";
#if defined(WALKING_RETURN_ENERGY) && WALKING_RETURN_ENERGY
  json += ",\"control_extension_deg\":" + String(foot_control_range::kExtensionDeg,1);
  json += ",\"control_extension_policy\":\"nearest_measured_end_segment_max5deg;in_range_flags_remain_measured_support\"";
#endif
  json += "}";
  return json;
}
