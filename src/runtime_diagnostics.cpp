#include "runtime_diagnostics.h"
#if defined(ARDUINO_ARCH_ESP32)
#include "diagnostic_journal.h"
#include <Arduino.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/soc.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdarg.h>
#if WALKING_STEP_ENERGY
#include "roller485_manager.h"
#include "mount45.h"
#if GRID_LINE_TRIAL
#include <M5Unified.h>
#endif
#include "foot_observer.h"
#include "run_control_worker.h"
extern Roller485Manager roller;
extern RunControlWorker run_control;
extern FootObserver feet;
#endif

namespace RuntimeDiag {
namespace {
constexpr uint32_t kLanes = static_cast<uint32_t>(Lane::Count);
struct Probe { uint32_t phase, last_ms, beats, detail, stack_free, core; };
using Memory = MemorySnapshot;
struct Boot { uint32_t id, reset, stage, failures; };
struct CameraDriver {
  uint32_t observed, created, active, requested, allocated, stack_seen, stack_free, at_ms;
};
struct Sample {
  uint32_t boot, at_ms, wifi_event, wifi_events, clients, ap_active;
  Probe lanes[kLanes]; Memory memory; CameraDriver camera_driver;
};
static_assert(__atomic_always_lock_free(sizeof(uint32_t), nullptr), "Diagnostic probes must be lock free");
RTC_NOINIT_ATTR volatile diagnostic_journal::Journal<Boot, 0x55444231> boot_journal;
RTC_NOINIT_ATTR volatile diagnostic_journal::Journal<Sample, 0x55445332> sample_journal;
Probe probes[kLanes]{};
// Keep the RTC journal layout unchanged. These live counters explicitly show
// when the displayed stack watermark was sampled and when scanning is paused.
struct StackScan { uint32_t allowed, count, at_ms, last_us, max_us; };
StackScan stack_scans[kLanes]{};
stack_scan::Schedule stack_schedules[kLanes];  // one owner per lane; never exported directly
Memory memory{};
uint32_t diagnostics_enabled = 0, run_active = 0;
uint32_t wifi_recovery_requested = 0;
uint32_t wifi_recoveries = 0;
// Updated by the HTTP owner and read independently over USB, even with the AP unreachable.
uint32_t last_http_write_ms = 0, http_complete_writes = 0, http_short_writes = 0;
uint32_t http_short_at_ms = 0, http_short_sent = 0, http_short_wanted = 0, http_short_errno = 0;
usb_diag::Parser usb_commands;
CameraDriver camera_driver{};
uint32_t event_id = 0, event_count = 0, clients = 0, ap_active = 0;
uint32_t camera_init_core = UINT32_MAX, camera_deinit_core = UINT32_MAX, wifi_event_core = UINT32_MAX;
uint32_t boot_stage = 0, boot_failures = 0;
Boot current_boot{}, previous_boot{};
Sample previous_sample{};
bool have_previous_boot = false, have_previous_sample = false;
bool observer_started = false;
uint32_t last_sample_ms = 0, last_report_ms = 0, report_started_ms = 0, dropped = 0;
constexpr size_t kReportBytes = 4096;
char* report = nullptr;
size_t report_length = 0, report_sent = 0;

uint32_t get(const uint32_t& value) { return __atomic_load_n(&value, __ATOMIC_RELAXED); }
void put(uint32_t& dest, uint32_t value) { __atomic_store_n(&dest, value, __ATOMIC_RELAXED); }
const char* stageName(uint32_t stage) {
  static const char* const names[] = {"usb_window", "m5", "logger", "imu", "camera", "roller",
      "runner", "control", "feet", "export", "web", "ready", "camera_power", "camera_driver"};
  return stage < sizeof(names) / sizeof(names[0]) ? names[stage] : "unknown";
}
const char* phaseName(uint32_t p) {
  static const char* const names[] = {"unseen", "wait", "control_service", "control_imu", "control_command",
      "control_runner", "control_finish", "control_idle", "snapshot", "publish", "imu_read", "imu_audit",
      "camera_capture", "camera_process", "camera_release", "camera_stop", "http_poll", "http_root",
      "http_status", "http_command", "http_manifest", "http_chunk", "http_json", "http_memory", "http_send",
      "http_close", "roller_init", "roller_io", "export_metadata", "export_crc", "export_compress"};
  static_assert(sizeof(names) / sizeof(names[0]) == static_cast<unsigned>(Phase::ExportCompress) + 1, "phase names");
  return p < sizeof(names) / sizeof(names[0]) ? names[p] : "unknown";
}
const char* reason(uint32_t reset) {
  switch (reset) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXTERNAL";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INTERRUPT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}
Sample capture() {
  Sample s{}; s.boot = current_boot.id;
  s.wifi_event = get(event_id); s.wifi_events = get(event_count);
  s.clients = get(clients); s.ap_active = get(ap_active);
  // Deliberately independent atomic fields: no live snapshot/spinlock or
  // unbounded seqlock retry if a producer hangs midway through its update.
  for (uint32_t i = 0; i < kLanes; ++i) {
    const auto& p = probes[i]; auto& d = s.lanes[i];
    d.phase = get(p.phase); d.last_ms = get(p.last_ms); d.beats = get(p.beats);
    d.detail = get(p.detail); d.stack_free = get(p.stack_free); d.core = get(p.core);
  }
  s.memory.at_ms = get(memory.at_ms); s.memory.internal_free = get(memory.internal_free);
  s.memory.internal_min = get(memory.internal_min); s.memory.largest = get(memory.largest);
  s.memory.dma_free = get(memory.dma_free); s.memory.psram_free = get(memory.psram_free);
  auto& c = s.camera_driver;
  c.observed = get(camera_driver.observed); c.created = get(camera_driver.created);
  c.active = get(camera_driver.active); c.requested = get(camera_driver.requested);
  c.allocated = get(camera_driver.allocated); c.stack_seen = get(camera_driver.stack_seen);
  c.stack_free = get(camera_driver.stack_free); c.at_ms = get(camera_driver.at_ms);
  // Producers can advance last_ms while fields are copied. Timestamp AFTER
  // the copy to avoid reporting an age of UINT32_MAX for a one-ms race.
  s.at_ms = millis();
  return s;
}
void append(const char* format, ...) {
  if (report_length >= kReportBytes - 1) return;
  va_list args; va_start(args, format);
  const size_t room = kReportBytes - report_length;
  const int n = vsnprintf(report + report_length, room, format, args);
  va_end(args);
  if (n > 0) report_length += static_cast<size_t>(n) < room ? static_cast<size_t>(n) : room - 1;
}
void appendSample(const char* label, const Sample& s) {
  static const char* const names[] = {"control", "imu", "camera", "http", "roller", "export"};
  append("USBDBG,%s,boot=%u,ms=%u,ap=%u,clients=%u,wifi_event=%u,wifi_events=%u\n",
      label, s.boot, s.at_ms, s.ap_active, s.clients, s.wifi_event, s.wifi_events);
  for (uint32_t i = 0; i < kLanes; ++i) {
    const auto& p = s.lanes[i];
    append("USBDBG,%s,%s,phase=%s,seen=%u,age_ms=%u,beats=%u,detail=%u,stack_bytes=%u,core=%u\n",
        label, names[i], phaseName(p.phase), p.beats != 0, s.at_ms - p.last_ms,
        p.beats, p.detail, p.stack_free, p.core);
  }
  const auto& c = s.camera_driver;
  append("USBDBG,%s,cam_task,observed=%u,created=%u,active=%u,requested_bytes=%u,allocated_bytes=%u,stack_seen=%u,stack_bytes=%u,stack_at_ms=%u\n",
      label, c.observed, c.created, c.active, c.requested, c.allocated,
      c.stack_seen, c.stack_free, c.at_ms);
  const auto& m = s.memory;
  append("USBDBG,%s,heap_at_ms=%u,internal=%u,min=%u,largest=%u,dma=%u,psram=%u\n",
      label, m.at_ms, m.internal_free, m.internal_min, m.largest, m.dma_free, m.psram_free);
}
void forceDownloadOnShutdown() { REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT); }
void tick() {
  // A bounded command listener remains available before Wi-Fi/IMU startup.
  // Merely connecting USB never enables periodic diagnostics.
  for (uint8_t i = 0; i < 32 && Serial.available() > 0; ++i) {
    const auto command = usb_commands.feed(static_cast<char>(Serial.read()));
    if (command == usb_diag::Command::WifiRecover) {
      if (runActive()) Serial.print("USBDBG,wifi_recovery=busy\n");
      else {
        put(wifi_recovery_requested, 1);
        Serial.print("USBDBG,wifi_recovery=queued\n");
      }
      continue;
    }
    if (command == usb_diag::Command::Download) {
      if (runActive()) {
        Serial.print("USBDBG,download=busy\n");
      } else if (esp_register_shutdown_handler(forceDownloadOnShutdown) == ESP_OK) {
        Serial.print("USBDBG,download=starting\n");
        vTaskDelay(pdMS_TO_TICKS(150));
        esp_restart();
      } else Serial.print("USBDBG,download=failed\n");
      continue;
    }
    if (command == usb_diag::Command::Enable) setEnabled(true);
    else if (command == usb_diag::Command::Disable) setEnabled(false);
    if (command != usb_diag::Command::None && Serial && Serial.availableForWrite() > 128) {
      const char* reply = command == usb_diag::Command::Unknown ? "USBDBG,unknown_command\n" :
          enabled() ? "USBDBG,diagnostics=ON\n" : "USBDBG,diagnostics=OFF\n";
      Serial.write(reinterpret_cast<const uint8_t*>(reply), strlen(reply));
    }
  }
  if (!enabled()) {
    // Retain export evidence across reset without heap scans or USB reporting.
    const auto export_phase = currentPhase(Lane::Export);
    if (export_phase == Phase::ExportMetadata || export_phase == Phase::ExportCrc) {
      const uint32_t now = millis();
      if (now - last_sample_ms >= 250 || !last_sample_ms) {
        sample_journal.save(capture()); last_sample_ms = now;
      }
      report_sent = report_length = 0;
      return;
    }
    report_sent = report_length = 0; last_sample_ms = last_report_ms = 0;
    return;
  }
  const uint32_t now = millis();
  if (now - last_sample_ms >= 250 || !last_sample_ms) {
    sample_journal.save(capture()); last_sample_ms = now;
  }
  if (report_sent < report_length && now - report_started_ms > 2000) {
    report_sent = report_length; ++dropped;
  }
  if (report_sent == report_length && (now - last_report_ms >= 1000 || !last_report_ms)) {
    report_sent = report_length = 0; report_started_ms = last_report_ms = now;
    if (!report) {
      static constexpr char unavailable[] = "USBDBG,report=psram_unavailable\n";
      if (Serial && Serial.availableForWrite() > 128)
        Serial.write(reinterpret_cast<const uint8_t*>(unavailable), sizeof(unavailable) - 1);
      return;
    }
#if defined(FOOT_SUPPORT_ENERGY) && FOOT_SUPPORT_ENERGY
    append("\nUSBDBG,boot,version=" RUNTIME_VERSION ",build=" RUNTIME_DIAGNOSTIC_BUILD_ID ",id=%u,reset=%s,reset_id=%u,stage=%s,failures=0x%08x,observer=%u,observer_stack_bytes=%u,usb_dropped=%u\n",
#else
    append("\nUSBDBG,boot,version=" RUNTIME_VERSION ",id=%u,reset=%s,reset_id=%u,stage=%s,failures=0x%08x,observer=%u,observer_stack_bytes=%u,usb_dropped=%u\n",
#endif
        current_boot.id, reason(current_boot.reset), current_boot.reset, stageName(get(boot_stage)),
        get(boot_failures), observer_started, heavyAllowed() ? uxTaskGetStackHighWaterMark(nullptr) : 0, dropped);
    append("USBDBG,mode,enabled=1,run_quiet=%u,heavy_scans_allowed=%u\n", runActive(), heavyAllowed());
#if WALKING_STEP_ENERGY
    if (heavyAllowed() && get(boot_stage) == static_cast<uint32_t>(Stage::Ready)) {
      const auto motor = roller.telemetrySnapshot();
      append("USBDBG,motor,io_ready=%u,requested_ma=%d,applied_ma=%d,measured_ma=%d,current_valid=%u,output=%u\n",
             motor.io_task_ready, motor.requested_current_mA, motor.applied_current_mA,
             motor.actual_current_mA, motor.current_valid, motor.output_raw);
      // Read immutable snapshots only, never poll the IMU or camera here.
      const auto st = run_control.snapshot();
      const auto &att = st.mekf_attitude;
      const auto &a = att.accel_g;
      const auto raw = mount45::sensor(-a.x,a.y,-a.z);
      const auto fixed=[](float x){return isfinite(x) ? int(lroundf(x)) : -99999;};
      append("USBDBG,mount,deg=%d,ready=%u,imu=%u,stable=%u,us=%u,xyz_mg=%d/%d/%d,lean_cd=%d,roll_cd=%d\n",
             mount45::degrees,st.ready,st.imu_ok,st.upright_stable,att.sample_us,
             fixed(1000*raw.x),fixed(1000*raw.y),fixed(1000*raw.z),fixed(100*att.pitch_deg),
             fixed(100*mekf6::radToDeg(mekf6::unitQuaternionRollRad(att.quaternion))));
      const auto fs = feet.snapshot();
      const auto &f = fs.latest;
      append("USBDBG,foot,seq=%u,frame=%u,zero=%s,n=%u,valid=%u/%u,x100=%d/%d,deg100=%d/%d,range=%u/%u\n",
             f.sequence,f.frame_valid,footZeroReasonName(fs.zero_reason),fs.zero_samples,
             f.right_valid,f.left_valid,fixed(100*f.right_x),fixed(100*f.left_x),
             fixed(100*f.right_deg),fixed(100*f.left_deg),f.right_in_range,f.left_in_range);
#if GRID_LINE_TRIAL
      const auto board=M5.getBoard();
      append("USBDBG,board,id=%u,imu_xy_swap=0,auto_would_swap=%u\n",unsigned(board),
             unsigned(board==m5::board_t::board_M5AtomS3R || board==m5::board_t::board_M5AtomS3RCam ||
                      board==m5::board_t::board_M5AtomS3RExt));
      append("USBDBG,grid,frames=%u,found=%u,feet=%u,copy_sum=%u,time_sum=%u,ready_sum=%u,y100=%d,period100=%d,mask=%u,frame_us=%u,staged=%u,long_gaps=%u,max_gap_us=%u,stale=%u,slope10000=%d,band_frame_us=%u\n",
             fs.grid_frames,fs.grid_found,fs.grid_feet,fs.grid_copy_sum,fs.grid_time_sum,fs.grid_ready_sum,
             fixed(100*fs.grid.view.y),fixed(100*fs.grid.view.period),unsigned(fs.grid.view.mask),
             uint32_t(f.frame_us),fs.grid_staged,fs.grid_long_gaps,fs.grid_max_gap_us,fs.grid_stale_gaps,
             fixed(10000*fs.grid.view.slope),uint32_t(fs.grid.frame_us));
#endif
    }
#endif
    append("USBDBG,wifi,recoveries=%u\n", get(wifi_recoveries));
    append("USBDBG,http_tx,complete_blocks=%u,last_complete_ms=%u,short_blocks=%u,last_short_ms=%u,sent=%u,wanted=%u,errno=%u\n",
           get(http_complete_writes), get(last_http_write_ms), get(http_short_writes), get(http_short_at_ms),
           get(http_short_sent), get(http_short_wanted), get(http_short_errno));
    if (have_previous_boot) {
      append("USBDBG,previous_boot,id=%u,stage=%s,failures=0x%08x,rtc_sample=%u\n",
          previous_boot.id, stageName(previous_boot.stage), previous_boot.failures, have_previous_sample);
      if (have_previous_sample) appendSample("previous", previous_sample);
    } else append("USBDBG,previous_boot,unavailable=1\n");
    appendSample("live", capture());
    constexpr Lane realtime_lanes[] = {Lane::Control, Lane::Imu};
    for (const auto lane : realtime_lanes) {
      const auto& s = stack_scans[static_cast<uint32_t>(lane)];
      const uint32_t at_ms = get(s.at_ms), count = get(s.count);
      append("USBDBG,stack_scan,%s,allowed=%u,count=%u,at_ms=%u,age_ms=%u,last_us=%u,max_us=%u\n",
          lane == Lane::Control ? "control" : "imu", get(s.allowed), count,
          at_ms, count ? static_cast<uint32_t>(millis() - at_ms) : 0,
          get(s.last_us), get(s.max_us));
    }
  }
  // Native HWCDC has a bounded ring. Never flush or wait for a PC to connect.
  // Timeout 0 is unsafe in this core's unsigned retry loop; use 1 ms plus a
  // checked 128-byte write. Leave room for the existing one-off MEKF message.
  if (report_sent < report_length && Serial) {
    const int room = Serial.availableForWrite();
    if (room > 256) {
      const size_t left = report_length - report_sent;
      report_sent += Serial.write(reinterpret_cast<const uint8_t*>(report + report_sent), left < 128 ? left : 128);
    }
  }
}
void observer(void*) { for (;;) { tick(); vTaskDelay(pdMS_TO_TICKS(20)); } }
}

bool enabled() { return get(diagnostics_enabled) != 0; }
ResetSnapshot resetSnapshot() {
  ResetSnapshot s;
  s.reason = current_boot.reset; s.name = reason(current_boot.reset);
  s.previous_export_valid = have_previous_sample;
  if (have_previous_sample) {
    const auto& p = previous_sample.lanes[static_cast<uint32_t>(Lane::Export)];
    s.previous_export_phase = p.phase; s.previous_export_bytes = p.detail;
  }
  return s;
}
void setEnabled(bool value) { put(diagnostics_enabled, value); }
bool runActive() { return get(run_active) != 0; }
ExecutionSnapshot executionSnapshot() {
  ExecutionSnapshot s;
  s.camera_init_core = static_cast<int32_t>(get(camera_init_core));
  s.camera_deinit_core = static_cast<int32_t>(get(camera_deinit_core));
  s.wifi_event_core = static_cast<int32_t>(get(wifi_event_core));
  return s;
}
void cameraLifecycleCore(bool initialize, int core) {
  put(initialize ? camera_init_core : camera_deinit_core, static_cast<uint32_t>(core));
}
void setRunActive(bool value) { put(run_active, value); }
MemorySnapshot memorySnapshot() {
  return {get(memory.at_ms), get(memory.internal_free), get(memory.internal_min),
      get(memory.largest), get(memory.dma_free), get(memory.psram_free)};
}
void boot(Stage stage) {
  current_boot.stage = static_cast<uint32_t>(stage);
  put(boot_stage, current_boot.stage); boot_journal.save(current_boot);
  if (stage != Stage::UsbWindow) sampleMemory();
}
void result(bool ok) {
  if (!ok) {
    current_boot.failures |= 1U << current_boot.stage;
    put(boot_failures, current_boot.failures); boot_journal.save(current_boot);
  }
}
void begin() {
  current_boot.reset = static_cast<uint32_t>(esp_reset_reason());
  // RTC contents after power-on are not evidence of the preceding power loss.
  have_previous_boot = current_boot.reset != ESP_RST_POWERON && boot_journal.latest(previous_boot) >= 0;
  have_previous_sample = have_previous_boot && sample_journal.latest(previous_sample) >= 0 &&
      previous_sample.boot == previous_boot.id;
  current_boot.id = have_previous_boot ? previous_boot.id + 1 : 1;
  boot_journal.clear(); sample_journal.clear(); boot(Stage::UsbWindow);
  // Allocate before the observer starts. USB reporting is separate from ISR and DMA storage.
  report = static_cast<char*>(ps_malloc(kReportBytes));
  result(report != nullptr);
  observer_started = true;
  if (xTaskCreatePinnedToCore(observer, "usb_diagnostics", 6144, nullptr, 2, nullptr, 0) != pdPASS) {
    observer_started = false; result(false);
  }
}
bool takeWifiRecoveryRequest() {
  return __atomic_exchange_n(&wifi_recovery_requested, 0U, __ATOMIC_RELAXED) != 0;
}
void wifiTransportRestored() { __atomic_add_fetch(&wifi_recoveries, 1U, __ATOMIC_RELAXED); }
void phase(Lane lane, Phase p) { put(probes[static_cast<uint32_t>(lane)].phase, static_cast<uint32_t>(p)); }
Phase currentPhase(Lane lane) { return static_cast<Phase>(get(probes[static_cast<uint32_t>(lane)].phase)); }
void beat(Lane lane, uint32_t detail, bool allow_stack_scan) {
  allow_stack_scan = allow_stack_scan && heavyAllowed();
  const uint32_t index = static_cast<uint32_t>(lane);
  auto& p = probes[index];
  auto& scan = stack_scans[index];
  const uint32_t now = millis();
  put(scan.allowed, allow_stack_scan);
  // Preserve owner-only scans and the one-second idle cadence. START_SYNC,
  // RUNNING and END_SYNC all defer this memory walk in the control/IMU tasks.
  stack_schedules[index].sampleIfDue(now, allow_stack_scan, [&]() {
    const uint32_t begin_us = micros();
    const uint32_t free_bytes = uxTaskGetStackHighWaterMark(nullptr);
    const uint32_t elapsed_us = static_cast<uint32_t>(micros() - begin_us);
    put(p.stack_free, free_bytes); put(p.core, xPortGetCoreID());
    put(scan.at_ms, now); put(scan.last_us, elapsed_us);
    if (elapsed_us > get(scan.max_us)) put(scan.max_us, elapsed_us);
    put(scan.count, get(scan.count) + 1);
  });
  put(p.detail, detail); put(p.last_ms, now); put(p.beats, get(p.beats) + 1);
}
void sampleMemory() {
  if (!heavyAllowed()) return;
  const uint32_t now = millis();
  if (now - get(memory.at_ms) < 1000) return;
  Scope diagnostic(Lane::Http, Phase::HttpMemory);
  put(memory.internal_free, heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  put(memory.internal_min, heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
  put(memory.largest, heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  put(memory.dma_free, heap_caps_get_free_size(MALLOC_CAP_DMA));
  put(memory.psram_free, heap_caps_get_free_size(MALLOC_CAP_SPIRAM)); put(memory.at_ms, now);
}
void cameraDriverTask(uint32_t requested, uint32_t allocated, bool created) {
  put(camera_driver.observed, 1); put(camera_driver.created, created);
  put(camera_driver.active, created); put(camera_driver.requested, requested);
  put(camera_driver.allocated, allocated); put(camera_driver.stack_seen, 0);
  put(camera_driver.stack_free, 0); put(camera_driver.at_ms, 0);
}
void cameraDriverStack(uint32_t free_bytes) {
  put(camera_driver.stack_free, free_bytes); put(camera_driver.at_ms, millis());
  put(camera_driver.stack_seen, 1);
}
void cameraDriverStopped() { put(camera_driver.active, 0); }
void wifiEvent(uint32_t event, int change, int active) {
  put(wifi_event_core, static_cast<uint32_t>(xPortGetCoreID()));
  put(event_id, event); put(event_count, get(event_count) + 1);
  if (active >= 0) { put(ap_active, active); if (!active) put(clients, 0); }
  if (change > 0) put(clients, get(clients) + 1);
  else if (change < 0 && get(clients)) put(clients, get(clients) - 1);
}
void httpWriteResult(size_t sent, size_t wanted, int error) {
  if (sent == wanted) {
    put(last_http_write_ms, millis());
    put(http_complete_writes, get(http_complete_writes) + 1);
  } else {
    put(http_short_at_ms, millis());
    put(http_short_sent, sent);
    put(http_short_wanted, wanted);
    put(http_short_errno, static_cast<uint32_t>(error));
    put(http_short_writes, get(http_short_writes) + 1);
  }
}
void pollFallback() { if (!observer_started) tick(); }
}
#endif
