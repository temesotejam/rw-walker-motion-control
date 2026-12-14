"""Exercise native v38 and legacy v24 camera tracking and row-buffer handoff."""
from pathlib import Path
import json
import re
import subprocess
import tempfile

from _project import ROOT
from fixtures import camera_pipeline


V24_FLAGS = (
    "FOOT_LOW_LATENCY_V20", "FOOT_SUPPORT_ASSIST", "FOOT_SUPPORT_LOCAL", "WALKING_RETURN_ENERGY",
    "FOOT_IMAGE_ROWS_TEST_READS", "FOOT_SPEED_V22", "FOOT_SPEED_FIX1", "FOOT_CAPTURE_V23",
    "FOOT_ROW_OVERLAP_V24",
)
FLAGS = (
    *V24_FLAGS, "FOOT_NATIVE_SKIP_V25", "FOOT_NATIVE_STREAM_V26", "FOOT_EXPORT_WEBFIX",
    "FOOT_COPY_DELTA_V27", "FOOT_TEMPLATE_PRUNE_V28", "FOOT_OVERLAP_ALWAYS_V29", "FOOT_RECEIVE_DIAG_V30",
    "FOOT_HISTOGRAM_V32", "FOOT_WORKER26_V34", "FOOT_LIVE_STATUS_V35", "FOOT_STABLE40_V36",
    "FOOT_CADENCE20_V37", "FOOT_PERIODIC_V38",
)


def check_export(tmp):
    """Serialize the actual grid foot rows with no free PSRAM after startup."""
    source = (ROOT/'src/foot_observer.cpp').read_text(encoding='utf8')
    header = (ROOT/'src/foot_observer.h').read_text(encoding='utf8')
    frame = header[header.index('struct FootFrame {'):header.index('struct FootPreviewInfo {')]
    row = source[source.index('  PsramString::ScratchRow row'):source.index('  const auto s = snapshot();', source.index('  PsramString::ScratchRow row'))]
    table = source[source.index('  CompactJsonTable<PsramString> table(json);'):]
    table = table[:table.index('  // Sparse supplemental table:')]
    program = r'''
#include "psram_string.h"
#include "compact_json_table.h"
#include "foot_calibration.h"
#include "foot_fast_policy.h"
#include "foot_motion_prediction.h"
#include "white_marker_tracker.h"
#include "walking/grid_line.h"
#include <iostream>
#include <cassert>
''' + frame + camera_pipeline.function(source, 'static String number(') + r'''
void format(PsramString& json, const FootSnapshot& s, const FootFrame* frames_) {
''' + row + table + r'''
}
int main() {
    PsramString out;
    assert(out.reserve(foot_fast_policy::kMetadataReserveBytes));
    host_psram_failure=true;
    PsramString old;
    assert(!old.reserve(8192));
    for (uint32_t n : {1182u,2048u}) {
        FootSnapshot s; s.count=n;
        std::vector<FootFrame> frames(n);
        for (uint32_t i=0;i<n;++i) {
            auto& f=frames[i];
            f.sequence=1+i; f.frame_us=300000000ull+i*20000;
            f.delivered_us=f.frame_us+22000; f.ready_us=f.control_observed_us=f.frame_us+27000;
            f.left_x=f.right_x=292.25; f.left_deg=f.right_deg=4.5f;
            if (i%2==0) { f.grid.period=32.5f; f.grid_us=3000; f.grid_ready_age_us=31000; }
        }
        out.clear();
        std::string prefix(96349,' '); out.append(prefix.data(),prefix.size());
        out += "{\"foot_frames\":";
        format(out,s,frames.data()); out += "}";
        assert(out.ok() && out.unusedTail(8193,1));
        std::cout << out.c_str() << "\n";
    }
    out.clear();
    std::string padding(foot_fast_policy::kMetadataReserveBytes-8193,'x');
    out.append(padding.data(),padding.size());
    {
        PsramString::ScratchRow last(out,8192);
        last+=padding.substr(0,8192).c_str();
        assert(last.ok() && strlen(last.c_str())==8192);
        out+="!";
        assert(!out.ok() && !strcmp(out.failureReason(),"capacity") && last.c_str()[0]=='x');
    }
    out.clear(); out.append(padding.data(),padding.size()); out+="x";
    {PsramString::ScratchRow shortRow(out,8192);assert(!shortRow.ok() && !out.ok());}
    out.clear(); assert(out.ok() && out.unusedTail(foot_fast_policy::kMetadataReserveBytes,1));
}
'''
    src, exe = tmp/'foot_export.cpp', tmp/'foot_export.exe'
    src.write_text(program, encoding='utf8')
    subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',
                    *(f'-D{x}=1' for x in (*FLAGS,'GRID_LINE_TRIAL','SUPPORT_TRANSFER_V39')),
                    '-I',ROOT/'test/fixtures/arduino','-I',ROOT/'src',src,
                    ROOT/'src/white_marker_tracker.cpp','-o',exe],check=True)
    lines = subprocess.check_output([exe]).splitlines()
    assert len(lines)==2
    for n, line in zip((1182,2048), lines):
        tab = json.loads(line)['foot_frames']
        assert len(tab['rows'])==n
        for i, values in enumerate(tab['rows']):
            assert len(values)==len(tab['fields'])
            record = dict(zip(tab['fields'], values))
            assert record['sequence']==i+1 and record['grid_us']==(0 if i%2 else 3000)
            assert record['grid_ready_age_us']==(0 if i%2 else 31000)
        print('PASS zero spare PSRAM', n, 'frames', len(line), 'bytes')


def check_retired(tmp):
    """Real DMA mailboxes: never prepare delivered or queue-discarded images again."""
    hal = (ROOT/'third_party/esp32_camera_f0bb429/cam_hal.c').read_text(encoding='utf8')
    (tmp/'esp_timer.h').write_text('#pragma once\ninline long long esp_timer_get_time(){return 9000000;}\n')
    (tmp/'retire.cpp').write_text(r'''
#include "camera_row_overlap.h"
#include <cstdlib>
#include <cstdio>
#define check(p) do { if(!(p)) {std::fprintf(stderr,"retire line %d\n",__LINE__);std::exit(1);} } while(0)
struct camera_fb_t {struct {int tv_sec, tv_usec;} timestamp;};
''' + camera_pipeline.function(hal, 'static inline camera_fb_t* rw_finish_overlap(') + r'''
using namespace foot_image_rows;
static uint64_t upper=0, lower=0;
static uint8_t a[kUpperBytes], b[kLowerBytes], raw[kRawFrameBytes];
int main(){
  check(camera_row_overlap::initialize(a,sizeof a,
    [](const GrayRowView&,uint64_t t,uint32_t,void*){upper=t;},nullptr));
  check(camera_row_overlap::initializeLower(b,sizeof b,
    [](const GrayRowView&,uint64_t t,uint32_t,int,void*){lower=t;},nullptr));
  camera_fb_t done{{2,500}};
  rw_camera_overlap_offer(raw,sizeof raw,2000500);
  check(rw_finish_overlap(&done)==&done);
  rw_camera_overlap_poll();
  check(!upper && !lower);
  // An old lower prefix and a newer upper prefix can coexist.
  rw_camera_overlap_offer(raw,sizeof raw,2000600);
  rw_camera_overlap_offer(raw,kUpperPrefixBytes,2000700);
  done.timestamp.tv_usec=600;
  rw_finish_overlap(&done);
  rw_camera_overlap_poll();
  check(upper==2000700 && !lower);
  rw_camera_overlap_offer(raw,sizeof raw,2000700);
  rw_camera_overlap_poll();
  check(lower==2000700);
  // An impossible future timestamp must not suppress subsequent valid work.
  rw_camera_overlap_retire(9000001);
  rw_camera_overlap_offer(raw,sizeof raw,2000800);
  rw_camera_overlap_poll();
  check(upper==2000800 && lower==2000800);
  const auto hi=rw_camera_overlap_stats(),lo=rw_camera_lower_overlap_stats();
  check(hi.skipped==1 && lo.skipped==2 && hi.consumed==2 && lo.consumed==2);
  puts("PASS retired exposures, mixed mailbox identity and future stamp");
}
''', encoding='utf8')
    subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',
                    *(f'-D{flag}=1' for flag in FLAGS),'-DGRID_LINE_TRIAL=1',
                    '-I',tmp,'-I',ROOT/'src',tmp/'retire.cpp',ROOT/'src/camera_row_overlap.cpp',
                    '-o',tmp/'retire.exe'], check=True)
    subprocess.run([tmp/'retire.exe'],check=True)


def main():
    legacy = camera_pipeline.fixture()
    code = legacy.replace(
        "assert(foot_fast_policy::kArchiveCapacity==1280);",
        "assert(foot_fast_policy::kArchiveCapacity==2048 && foot_fast_policy::kWorkerPeriodUs==20000);",
    )
    # 120 frames provide the fixture with the required 2 s dwell at the 20 ms cadence.
    indices = {"69": "119", "70": "120", "78": "128", "81": "131"}
    for signature in ("static std::vector<Plan> scenario()", "static void fullPipeline()"):
        section = camera_pipeline.function(code, signature)
        updated = re.sub(r"\b(69|70|78|81)\b", lambda match: indices[match[0]], section)
        code = code.replace(section, updated)
    with tempfile.TemporaryDirectory(prefix="foot-pipeline-") as temp:
        tmp = Path(temp)
        check_retired(tmp)
        check_export(tmp)
        (tmp / "Arduino.h").write_text(camera_pipeline.ARDUINO, encoding="utf8")
        for name, flags, fixture in (("v38", FLAGS, code), ("v24", V24_FLAGS, legacy),
                                     ("grid45", (*FLAGS, "GRID_LINE_TRIAL"), code)):
            source = tmp / f"{name}.cpp"
            source.write_text(fixture, encoding="utf8")
            binary = tmp / f"{name}.exe"
            subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                *(f"-D{flag}=1" for flag in flags),
                "-I", tmp, "-I", ROOT / "src", source, ROOT / "src/white_marker_tracker.cpp",
                ROOT / "src/foot_angle_estimator.cpp", "-o", binary,
            ], check=True)
            subprocess.run([binary], check=True)
    print("PASS v38 and grid45 observers at 20 ms cadence and v24 legacy row-buffer fallback")


if __name__ == "__main__":
    main()
