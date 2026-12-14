#include <algorithm>
#include <cassert>
#include <cstring>
#include <vector>
#include "export_protocol.h"
#include "step_energy_log.h"

int main() {
  using namespace step_energy_log;
  std::vector<uint8_t> memory(5*1024*1024,0xab);
  const uint32_t epoch=UINT32_MAX-100;
  Archive a;
  assert(!a.begin(memory.data(),10000,0,epoch,1,0.,0.));
  assert(!a.begin(memory.data(),memory.size(),memory.size()-Archive::kBytes+1,epoch,1,0.,0.));
  assert(a.begin(memory.data(),memory.size(),1720000,epoch,1,0.,0.));
  assert(a.sample_bytes>=21000*172); // 42 s including both sync windows at 500 Hz
  assert(!a.begin(memory.data(),memory.size(),0,epoch,1,0.,0.));
  step_energy::Policy law;
  law.reset(1);
  for (uint32_t tick=0; tick<kRows; ++tick) {
    step_energy::Sensors s{tick,int32_t(tick*5000)-30000,.04,.28,.01,180.,.11,.12};
    Io io{}; io.evaluated=true; io.decision_us=tick*5000+247;
    io.submit_called=true; io.submit_ok=true; io.guard_mask=256; io.request_sequence=tick+1;
    auto decision=law.step(s,whole_body::Motion{},io.decision_us);
#if GRID_LINE_TRIAL
    io.shadow.sequence=tick+4;
    io.shadow.receipt_us=io.decision_us-100;
    io.shadow.ma=-127;
    io.shadow.flags=grid_study::Evaluated|grid_study::Valid;
#endif
    a.add(encode(s,decision,io));
    a.addWrite(epoch+io.decision_us,{tick+1,epoch+io.decision_us+52,7,1,CurrentWrite});
  }
  assert(a.count==6000 && a.write_count==6000 && !a.dropped && !a.write_dropped);
  a.add(Row{}); assert(a.count==kRows && a.dropped==1);
  a.addWrite(epoch-1,{}); assert(a.write_count==6000); // completion requested before this run
  a.addWrite(epoch+30100000,{9000,epoch+30110000,0,1,LeaseZero});
  a.seal(epoch+31000000);
  a.addWrite(epoch+30100000,{}); a.add(Row{});
  assert(a.write_count==6001 && a.count==6000 && a.dropped==1);
  assert(std::all_of(memory.begin(),memory.begin()+a.sample_bytes,[](auto value){return value==0xab;}));
  Row first,last; std::memcpy(&first,a.rows,sizeof(first)); std::memcpy(&last,a.rows+(kRows-1)*sizeof(last),sizeof(last));
  assert(first.tick==0 && last.tick==5999 && last.decision_us==29995247 && last.capture_us==29965000);
  assert(last.left_rad==.11 && last.yaw_right_rad==.01 && last.request_sequence==6000);
#if GRID_LINE_TRIAL
  assert(last.shadow.sequence==6003 && last.shadow.ma==-127 && last.shadow.receipt_us==29995147);
#endif
  assert((last.bits&0xc5ff)==(256u | (1u<<10) | (1u<<14) | (1u<<15)));
  Write stop; std::memcpy(&stop,a.writes+6000*sizeof(stop),sizeof(stop)); assert(stop.ok && stop.kind==LeaseZero);

  // The same span copy/hash and ranges used by paused/resumed HTTP reads.
  export_protocol::Span spans[]={{memory.data(),172},{a.writes,a.write_count*sizeof(Write)},{a.rows,a.count*sizeof(Row)}};
  std::vector<uint8_t> full;
  uint32_t crc=0;
  for (auto s:spans) { crc=export_protocol::crc32(crc,s.data,s.length); full.insert(full.end(),s.data,s.data+s.length); }
  assert(crc==export_protocol::crc32(0,full.data(),full.size()));
  std::vector<uint8_t> segment(4096);
  for(size_t off=0;off<full.size();off+=4093) {
    size_t len=std::min(size_t(4096),full.size()-off);
    assert(export_protocol::copy(spans,3,full.size(),off,segment.data(),len));
    assert(!std::memcmp(segment.data(),full.data()+off,len));
  }
  a=Archive{};
  assert(a.begin(memory.data(),memory.size(),0,100, -1,0.,0.));
  a.addWrite(99,{}); assert(!a.write_count && !a.dropped && a.start_sign==-1);
  for(uint32_t i=0;i<kWrites+1u;++i) a.addWrite(100,{});
  assert(a.write_count==kWrites && a.write_dropped==1);
}
