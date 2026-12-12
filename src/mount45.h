#pragma once

// M5Unified sensor axes -> previous mount axes. The pre-existing MEKF
// adapter D = diag(-1,1,-1) and fitted Y gain are applied downstream.
// A positive mount angle increases atan2(sensor.y, -sensor.z) at rest.
namespace mount45 {
constexpr int degrees = 45;
constexpr float c = .7071067811865475f;
constexpr float s = degrees > 0 ? c : -c;
static_assert(degrees == 45 || degrees == -45, "45-degree plate only");
// In the corrected frame, gravity must point closer to upright than
// to lying flat. Use only for foot zero / starting, never during motion.
inline bool uprightSide(float y, float z) {
  return -z > y && -z > -y;
}
struct Vector { float x, y, z; };
inline Vector legacy(float x, float y, float z) {
  return {x, c*y + s*z, -s*y + c*z};
}
inline Vector sensor(float x, float y, float z) {
  return {x, c*y - s*z, s*y + c*z};
}
}
