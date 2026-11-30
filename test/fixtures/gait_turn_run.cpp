#include "gait_turn_run.h"
#include "foot_fast_policy.h"
#include "psram_string.h"
#include <cassert>
#include <iostream>

void exportRun(const GaitTurnRun& run, size_t prefix = 0) {
  PsramString json;
  assert(json.reserve(foot_fast_policy::kMetadataHardBudgetBytes));
  json += "{\"start\":0";
  if (prefix) { const std::string spaces(prefix, ' '); json.append(spaces.data(), spaces.size()); }
  run.append(json);
  json += "}";
  assert(json.ok());
  // Omit padding from the serialized test output.
  for (const char* c = json.c_str(); *c; ++c) if (*c != ' ') std::cout << *c;
  std::cout << '\n';
}

void cycles(GaitTurnRun& run, unsigned count) {
  constexpr uint64_t epoch = 2300000;
  run.peak(1, 100, 0);
  for (unsigned i = 0; i < count; ++i) {
    for (unsigned j = 1; j <= 24; ++j) {
      const uint32_t ms = 100 + i * 600 + j * 25;
      periodic_foot::Packet packet;
      packet.count = packet.left.sequence = packet.right.sequence = i * 24 + j;
      packet.epoch_us = epoch;
      packet.published_us = epoch + ms * 1000;
      packet.left.image_us = packet.right.image_us = packet.published_us - 10000;
      const float reach = i == 2 ? 2.5f : 8.f;
      packet.left.measured = j > 12 ? reach : 0.f;
      packet.right.measured = 2.f + (j <= 12 ? 1 : 0); // 2 deg startup camera difference.
      run.observe(packet);
      if (j == 12 || j == 24) run.peak(j == 12 ? -1 : 1, ms, -.01f * (ms - 100));
    }
  }
}

static void alignedStart(GaitTurnRun& run) {
  constexpr uint64_t epoch=2300000;
  auto frame=[&](unsigned i,float left,float right,uint16_t id=7) {
    const auto us=epoch+i*20000;
    run.observeAlignedStart(id,epoch,epoch,us,us+5000,true,left,right);
  };
  run.start(true,7);
  for (unsigned i=0;i<5;++i) frame(i,0,0,6);
  assert(!run.alignedStart().valid());
  for (unsigned i=0;i<4;++i) frame(i,3,5);
  frame(3,3,5);  // Same exposure cannot finish the mean.
  assert(!run.alignedStart().valid());
  frame(4,3,5);
  assert(run.alignedStart().valid() && run.alignedStart().difference()==2);
  run.sealAlignedStart();
  frame(5,0,-9);
  assert(run.alignedStart().difference()==2);
}

int main() {
  GaitTurnRun run;
  run.begin(ps_malloc);
  run.start(false);
  cycles(run, 2);
  assert(!run.status().enabled && !run.status().confirmed_ms);
  exportRun(run);
  run.start(true,8);
  for(unsigned i=0;i<4;++i)
    run.observeAlignedStart(8,2300000,2300000,2300000+i*25000,2310000+i*25000,true,0,0);
  run.observeAlignedStart(8,2300001,2300000,2400000,2410000,true,0,0);
  assert(!run.alignedStart().valid()); // A different epoch cannot supply the fifth image.
  run.sealAlignedStart();
  run.observeAlignedStart(8,2300000,2300000,2400000,2410000,true,0,0);
  assert(!run.alignedStart().valid()); // No calibration from an already moving foot.
  alignedStart(run);
  cycles(run, 3);
  assert(run.status().confirmed_ms == 1900 && run.status().confirmed_side == 1);
  run.peak(-1, 2200, -21); // Next cycle has no camera observations.
  run.peak(1, 2500, -24);
  assert(run.status().latest.reason == gait_turn::Reason::Coverage && run.status().confirmed_ms == 1900);
  exportRun(run);
  exportRun(run, foot_fast_policy::kSupportAuditEndBytes - 4096);
  run.start(false);
  assert(!run.status().confirmed_ms && !run.status().latest.end_ms);
  exportRun(run);
  GaitTurnRun unavailable;
  unavailable.begin([](size_t) -> void* { return nullptr; });
  alignedStart(unavailable);
  cycles(unavailable, 2);
  assert(unavailable.status().confirmed_side == 1);
  exportRun(unavailable);
}
