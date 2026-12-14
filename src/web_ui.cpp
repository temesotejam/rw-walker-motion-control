#include "models/work_target_policy.h"
#include "web_ui.h"
#include "periodic_foot_stream.h"
#if defined(FOOT_NATIVE_SKIP_V25) && FOOT_NATIVE_SKIP_V25
#include "camera_frame_ready.h"
#endif
#include "config.h"
#include <freefoot_runtime_web.h>
#include "runtime_page_encoding.h"
#include "runtime_diagnostics.h"
#include "foot_calibration_diagnostics.h"
#include "control_setup/foot_support_start.h"
#include <WiFi.h>
#include <esp_timer.h>
#include <esp_system.h>
#include "export_gzip.h"
#include <cmath>
#include <memory>
#include <new>
#include <errno.h>

static_assert(ARDUINO_EVENT_RUNNING_CORE == 0, "Wi-Fi events must run outside the control core");

static String num(float x) { return isfinite(x) ? String(x, 4) : String("null"); }
#if WALKING_TURN_OBSERVER
// The HTTP task only reads the control worker's published copy.
static String gaitTurnField(const RunControlSnapshot& snapshot) {
  const auto& turn = snapshot.gait_turn;
  if (!turn.enabled) return String();
  const auto& last = turn.latest;
  return String(",\"gait_turn\":{\"start_ms\":") + String(last.start_ms) +
      ",\"mid_ms\":" + String(last.mid_ms) + ",\"end_ms\":" + String(last.end_ms) +
      ",\"reason\":\"" + gait_turn::reasonName(last.reason) + "\",\"left_deg\":" + num(last.left_deg) +
      ",\"right_deg\":" + num(last.right_deg) + ",\"yaw_delta_deg\":" + num(last.yaw_delta_deg) +
      ",\"pair_yaw_delta_deg\":" + num(last.pair_yaw_delta_deg) +
      ",\"weak_side\":" + String(int(last.weak_side)) + ",\"confirmed_ms\":" + String(turn.confirmed_ms) +
      ",\"confirmed_side\":" + String(int(turn.confirmed_side)) + "}";
}
#endif
static bool unsignedArg(const String& text, uint32_t& value);
static bool controlStopped(const RunControlSnapshot& s) {
  return !s.running && !s.pulse_active && s.motor_cmd_mA == 0 &&
      !s.upright_reference_capturing && !s.equilibrium_capturing &&
      s.heartbeat_us && static_cast<uint32_t>(micros() - s.heartbeat_us) < 500000;
}
static bool terminalRun(const RunControlSnapshot& s) {
  return !strcmp(s.state_name, "FINISHED") || !strcmp(s.state_name, "ESTOP");
}
static const char* phase(ImmutableExport::Phase p) {
  switch (p) {
    case ImmutableExport::Phase::Building: return "building";
    case ImmutableExport::Phase::Ready: return "ready";
    case ImmutableExport::Phase::Error: return "error";
    default: return "empty";
  }
}
void WebUi::begin(BoundedWriteWebServer& s, RunControlWorker& control, FootObserver& feet, ImmutableExport& exporter) {
  server_ = &s; control_ = &control; feet_ = &feet; export_ = &exporter;
  RuntimeDiag::result(reserveChunkBuffer());
  status_json_.reserve(16384); // HTTP owner reuses fixed PSRAM storage.
  preview_buffer_ = static_cast<uint8_t*>(ps_malloc(FootObserver::kPreviewBytes));
  WiFi.onEvent([this](arduino_event_id_t event, arduino_event_info_t) {
    RuntimeDiag::wifiEvent(static_cast<uint32_t>(event),
        event == ARDUINO_EVENT_WIFI_AP_STACONNECTED ? 1 : event == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED ? -1 : 0,
        event == ARDUINO_EVENT_WIFI_AP_START ? 1 : event == ARDUINO_EVENT_WIFI_AP_STOP ? 0 : -1);
  });
  const bool ap_ready = startWifiAp();
  RuntimeDiag::result(ap_ready);
  boot_id_ = esp_random();
  const char* request_headers[] = {"Accept-Encoding"};
  s.collectHeaders(request_headers, 1);
  s.on("/", HTTP_GET, [this]() {
#if !FOOT_PERIODIC_V38
    if (quietResponse()) return;
#endif
    RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpRoot);
    server_->sendHeader("Cache-Control", "no-store");
    server_->sendHeader("Vary", "Accept-Encoding");
    const auto encoding = runtime_page::selectEncoding(server_->header("Accept-Encoding").c_str());
    if (encoding == runtime_page::Encoding::Gzip) {
      server_->sendHeader("Content-Encoding", "gzip");
      server_->send_P(200, "text/html; charset=utf-8", RUNTIME_HTML_GZIP, sizeof(RUNTIME_HTML_GZIP) - 1);
    } else if (encoding == runtime_page::Encoding::Identity) {
      server_->send_P(200, "text/html; charset=utf-8", RUNTIME_HTML, sizeof(RUNTIME_HTML) - 1);
    } else {
      server_->send(406, "text/plain", "");
      return;
    }
    // A sealed run can still be unreachable after its quiet-period repair.
    // Only a sustained stall while serving the actual page arms another check.
    if (server_->lastResponse() == BoundedWriteWebServer::Response::Stalled &&
        recovery_.sealedAfterRadioRepair()) http_stall_.stalled(millis());
  });
  s.on("/status.json", HTTP_GET, [this]() { status(); });
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
  s.on("/camera/latency.json", HTTP_GET, [this]() { cameraLatency(); });
#endif
  s.on("/vision/capture", HTTP_POST, [this]() { previewCapture(); });
  s.on("/vision/chunk", HTTP_GET, [this]() { previewChunk(); });
  s.on("/start-energy-control-autonomous", HTTP_POST, [this]() { command(RunControlWorker::Command::Start); });
  s.on("/start-energy-control-autonomous/reverse", HTTP_POST, [this]() { command(RunControlWorker::Command::Start, true); });
  s.on("/clear", HTTP_POST, [this]() { command(RunControlWorker::Command::Clear); });
  s.on("/lateral-cg/capture", HTTP_POST, [this]() { command(RunControlWorker::Command::CaptureEquilibrium); });
  s.on("/lateral-cg/set", HTTP_POST, [this]() { command(RunControlWorker::Command::SetLateralCg); });
  s.on("/upright-reference/capture", HTTP_POST, [this]() { command(RunControlWorker::Command::CaptureUprightReference); });
  s.on("/stop", HTTP_POST, [this]() {
    RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpCommand);
    const bool ok = control_->requestStop();
    offline_.cancel(millis());
    server_->send(ok ? 202 : 503, "text/plain", ok ? "stop_queued" : "controller_unavailable");
  });
  s.on("/export/prepare", HTTP_POST, [this]() {
    if (offline_.busy()) { server_->send(409, "text/plain", "run_preparing"); return; }
    RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpCommand);
    uint32_t client = 0;
    if (server_->hasArg("client") && (!unsignedArg(server_->arg("client"), client) || !client)) {
      server_->send(400, "text/plain", "invalid_export_client"); return;
    }
    const bool ok = prepareCompletedExport();
    if (ok) {
      recovery_.downloadRequested(millis(), client);
      updateExportPriority();
    }
    server_->send(ok ? 202 : 409, "text/plain", ok ? "preparing" : "completed_run_required");
  });
  s.on("/export/pause", HTTP_POST, [this]() {
    uint32_t client, boot, run;
    const bool ok = unsignedArg(server_->arg("boot_id"), boot) && boot == boot_id_ &&
        unsignedArg(server_->arg("run_id"), run) && run == export_->status().run_id &&
        unsignedArg(server_->arg("client"), client) && recovery_.pauseDownload(client);
    if (ok) updateExportPriority();
    server_->send(ok ? 200 : 409, "text/plain", ok ? "paused" : "export_session_mismatch");
  });
  s.on("/export/manifest", HTTP_GET, [this]() { manifest(); });
  s.on("/export/complete", HTTP_POST, [this]() { confirmExport(); });
  s.on("/export/chunk", HTTP_GET, [this]() { chunk(); });
  s.on("/diagnostics/usb", HTTP_POST, [this]() {
    if (offline_.busy()) { server_->send(409, "text/plain", "run_preparing"); return; }
    const String value = server_->arg("enabled");
    if (value != "1" && value != "0") { server_->send(400, "text/plain", "enabled_0_or_1_required"); return; }
    RuntimeDiag::setEnabled(value == "1");
    server_->send(200, "text/plain", RuntimeDiag::enabled() ? "diagnostics_on" : "diagnostics_off");
  });
  s.on("/download/rwlog", HTTP_GET, [this]() {
    server_->send(410, "text/plain", "Open http://192.168.4.1/ and use resumable RWLOG download.");
  });
  s.onNotFound([this]() { server_->send(404, "text/plain", "not_found"); });
  s.enableDelay(false);
  const bool listening = ap_ready && startHttpListener();
  if (ap_ready) RuntimeDiag::result(listening);
  wifi_restart_.afterStartup(millis(), ap_ready, listening);
}
void WebUi::update() {
  if (export_priority_active_) updateExportPriority();
  if (wifi_restart_.active()) {
    const auto count = wifi_restart_.count();
    wifi_restart_.update(millis(), *this);
    if (wifi_restart_.count() != count) RuntimeDiag::wifiTransportRestored();
    RuntimeDiag::beat(RuntimeDiag::Lane::Http);
    return;
  }
  if (offline_.busy()) {
    http_stall_.clear();
#if FOOT_PERIODIC_V38
    if (server_) server_->handleClient();
#else
    if (offline_.serving() && server_) server_->handleClient();
#endif
    const uint32_t now = millis();
    if (now - offline_poll_ms_ >= 20) { offline_poll_ms_ = now; offline_.update(now, *this); }
    return;
  }
  RuntimeDiag::phase(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpPoll);
  if (listener_rebind_pending_ && millis() - last_listener_bind_ms_ >= 1000) {
    last_listener_bind_ms_ = millis();
    listener_rebind_pending_ = !startHttpListener();
  }
  if (server_) server_->handleClient();
  const uint32_t now = millis();
  const auto response = server_ ? server_->lastResponse() : BoundedWriteWebServer::Response::None;
  if (response != BoundedWriteWebServer::Response::None) recovery_.onRequest(now);
  if (response == BoundedWriteWebServer::Response::Complete) http_stall_.clear();
  if (response == BoundedWriteWebServer::Response::Stalled && !offline_.busy() &&
      !strcmp(control_->snapshot().state_name, "READY_TO_MEASURE")) http_stall_.stalled(now);
  if ((recovery_.awaitingDownload() || http_stall_.due(now)) && now - recovery_poll_ms_ >= 100) {
    recovery_poll_ms_ = now;
    const auto s = export_->status();
    recovery_.buildProgress(now, s.metadata_bytes + s.hashed_bytes);
    requestWifiRecovery(false);
  }
  RuntimeDiag::sampleMemory();
  RuntimeDiag::beat(RuntimeDiag::Lane::Http);
  RuntimeDiag::phase(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::Wait);
}
void WebUi::updateExportPriority() {
  const bool wanted = !offline_.busy() && recovery_.priorityRequested(millis());
  if (wanted == export_priority_active_) return;
  if (wanted) {
    const auto s = control_->snapshot();
    if (!s.downloadable || !control_->commandsSettled() || !terminalRun(s) || !controlStopped(s)) return;
  }
  export_priority_active_ = wanted;
  feet_->setExportQuiet(wanted);
}
bool WebUi::deferCameraDiagnostics() {
  if (!export_priority_active_) return false;
  server_->sendHeader("Retry-After", "5");
  server_->sendHeader("Cache-Control", "no-store");
  server_->send(503, "text/plain; charset=utf-8", "RWLOG転送中です。完了後にもう一度お試しください。");
  return true;
}
bool WebUi::requestWifiRecovery() { return requestWifiRecovery(true); }
bool WebUi::requestWifiRecovery(bool manual) {
  if (!server_ || !control_ || offline_.busy() || wifi_restart_.active()) return false;
  if (!control_->commandsSettled()) return false;
  const auto s = control_->snapshot();
  const uint32_t now = millis();
  const bool ready = !strcmp(s.state_name, "READY_TO_MEASURE");
  bool confirmed_stall = http_stall_.due(now);
  if (confirmed_stall && !ready &&
      !(terminalRun(s) && recovery_.sealedAfterRadioRepair() && WiFi.softAPgetStationNum() > 0)) {
    http_stall_.clear(); // Client departed, export began, or the run changed.
    confirmed_stall = false;
  }
  const bool stopped = controlStopped(s) && (terminalRun(s) || ((manual || confirmed_stall) && ready));
  const auto repair = recovery_.requestRepair(now, stopped, manual || confirmed_stall);
  if (repair == ExportTransportRecovery::Repair::None) return false;
  if (repair == ExportTransportRecovery::Repair::HttpListener) {
    closeHttpTransport();
    last_listener_bind_ms_ = now;
    listener_rebind_pending_ = !startHttpListener();
    return true;
  }
  listener_rebind_pending_ = false;
  http_stall_.repairIssued();
  wifi_restart_.request();
  return true;
}
void WebUi::closeHttpTransport() { server_->closeTransport(); }
bool WebUi::stopWifiRadio() { return WiFi.mode(WIFI_OFF); }
bool WebUi::startWifiAp() {
  const IPAddress ip(192,168,4,1);
  return WiFi.mode(WIFI_AP) && WiFi.softAP(Config::AP_SSID, Config::AP_PASS, Config::AP_CHANNEL) &&
         WiFi.softAPConfig(ip, ip, IPAddress(255,255,255,0));
}
bool WebUi::startHttpListener() {
  server_->begin();
  return server_->listening();
}
bool WebUi::stopServer() {
#if FOOT_PERIODIC_V38
  return server_->listening();
#else
  server_->client().stop();
  server_->stop();
  return !server_->listening();
#endif
}
bool WebUi::queueStart() {
  start_command_id_ = control_->commandState().submitted + 1;
  start_submitted_ = control_->request(RunControlWorker::Command::Start, start_target_deg_,
                                       start_input_peak_percent_, start_input_current_mA_,
                                       start_brake_max_ms_, start_peak_adaptation_enabled_,
                                       start_energy_bridge_enabled_, start_negative_probe_mode_, start_reverse_);
  return start_submitted_;
}
OfflineRunSession::StartResult WebUi::startResult() {
  if (!start_submitted_) return OfflineRunSession::StartResult::Rejected;
  const auto c = control_->commandState();
  if (c.pending || c.completed != start_command_id_ || !control_->commandPublished(start_command_id_))
    return OfflineRunSession::StartResult::Pending;
  if (!c.ok) return OfflineRunSession::StartResult::Rejected;
  if (!start_observed_) { recovery_.startRun(); start_observed_ = true; }
  return OfflineRunSession::StartResult::Started;
}
bool WebUi::runActive() const { return control_->active(); }
void WebUi::cancelStart() { if (!cancel_sent_) cancel_sent_ = control_->requestStop(); }
bool WebUi::restoreTransport() {
#if FOOT_PERIODIC_V38
  if (server_->listening()) return true;
#endif
  // AP/netif/DHCP were never stopped. Rebind only port 80, preserving routes,
  // boot ID, buffers, sealed logs and ImmutableExport token/CRC/metadata.
  // Also close a client left by cancellation during the response-drain phase.
  server_->client().stop();
  server_->begin();
  return server_->listening();
}
void WebUi::transportReady() { RuntimeDiag::setRunActive(false); }
bool WebUi::prepareCompletedExport() {
  const auto cmd = control_->commandState();
  if (cmd.pending || !control_->commandPublished(cmd.completed)) return false;
  const auto st = control_->snapshot();
  if (st.running || !st.downloadable) return false;
  recovery_.sealed(millis());
  return export_->prepare();
}
bool WebUi::quietResponse() {
  if (!offline_.busy()) return false;
  char json[160];
  snprintf(json, sizeof(json), "{\"offline_run\":true,\"phase\":\"%s\",\"wait_ms\":%lu}",
      offline_.name(), static_cast<unsigned long>(offline_.displayWaitMs(millis())));
  server_->sendHeader("Cache-Control", "no-store"); server_->send(200, "application/json", json);
  return true;
}
void WebUi::command(RunControlWorker::Command cmd, bool reverse_start) {
  if (offline_.busy()) { server_->send(409, "text/plain", "run_preparing"); return; }
  if (cmd == RunControlWorker::Command::Clear && recovery_.priorityRequested(millis())) {
    server_->send(409, "text/plain", "export_in_progress"); return;
  }
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpCommand);
  if (server_->hasArg("timing_ms")) {
    server_->send(400, "text/plain", "fixed_3ms_reload_page"); return;
  }
  const auto st = control_->snapshot();
  if (st.running || control_->commandState().pending || export_->status().phase == ImmutableExport::Phase::Building) {
    server_->send(409, "text/plain", "busy"); return;
  }
  if (cmd == RunControlWorker::Command::Start &&
      (export_->status().phase != ImmutableExport::Phase::Empty || !st.ready)) {
    server_->send(409, "text/plain", "clear_previous_run_first"); return;
  }
  const String model = cmd == RunControlWorker::Command::Start ? server_->arg("energy_model") : String();
  if (model.startsWith("work_control_")) {
    server_->send(400,"text/plain","walking_mode_changed_reload_page"); return;
  }
  const bool work_control = model == "work_control";
  if (cmd == RunControlWorker::Command::Start && !work_start_policy::referenceAllowed(
      work_control,
      upright_reference::valid(st.upright_reference))) {
    server_->send(409, "text/plain", "upright_reference_required"); return;
  }
  if ((cmd == RunControlWorker::Command::CaptureUprightReference ||
       cmd == RunControlWorker::Command::CaptureEquilibrium || cmd == RunControlWorker::Command::SetLateralCg) &&
      (!st.imu_ok || !st.heartbeat_us || static_cast<uint32_t>(micros() - st.heartbeat_us) >= 500000 ||
       st.pulse_active || st.motor_cmd_mA != 0 ||
       (String(st.state_name) != "READY_TO_MEASURE" && String(st.state_name) != "FINISHED" && String(st.state_name) != "ESTOP"))) {
    server_->send(409, "text/plain", "upright_reference_requires_stopped"); return;
  }
  if (cmd == RunControlWorker::Command::SetLateralCg) {
    const String text=server_->arg("shift_mm");char* end=nullptr;
    const float mm=strtof(text.c_str(),&end);
    if (text.length()==0 || end==text.c_str() || *end || !std::isfinite(mm) || std::fabs(mm)>lateral_cg::kMaxShiftMm) {
      server_->send(400,"text/plain","lateral_cg_shift_invalid");return;
    }
    const bool ok=control_->request(cmd,mm);
    server_->send(ok ? 202 : 409,"text/plain",ok ? "command_queued" : "command_busy");return;
  }
  if (cmd == RunControlWorker::Command::Start) {
    float target_deg;
    if (!server_->hasArg("target_deg") ||
        !autonomous_target::parse(server_->arg("target_deg").c_str(), target_deg)) {
      server_->send(400, "text/plain", "target_deg_8_10_12_required_reload_page"); return;
    }
    float input_peak_percent;
    if (!server_->hasArg("input_peak_percent") ||
        !autonomous_input_percent::parse(server_->arg("input_peak_percent").c_str(), input_peak_percent)) {
      server_->send(400, "text/plain", "input_peak_percent_must_be_zero_for_energy_control"); return;
    }
    int16_t input_current_mA;
    if (!server_->hasArg("input_current_mA") ||
        !autonomous_input_current::parse(server_->arg("input_current_mA").c_str(), input_current_mA)) {
      server_->send(400, "text/plain", "input_current_mA_100_to_1200_step_10_required_reload_page"); return;
    }
    uint16_t brake_max_ms;
    if (!server_->hasArg("brake_max_ms") ||
        !autonomous_brake_limit::parse(server_->arg("brake_max_ms").c_str(), brake_max_ms)) {
      server_->send(400, "text/plain", "negative_width_invalid_reload_page"); return;
    }
    if (!server_->hasArg("peak_adaptation") ||
        (server_->arg("peak_adaptation") != "0" && server_->arg("peak_adaptation") != "1")) {
      server_->send(400, "text/plain", "peak_adaptation_0_or_1_required_reload_page"); return;
    }
    const bool peak_adaptation_enabled = server_->arg("peak_adaptation") == "1";
    if (!server_->hasArg("energy_model") ||
        (server_->arg("energy_model") != "bridge" && server_->arg("energy_model") != "quadratic" &&
         server_->arg("energy_model") != "bridge_probe" &&
         server_->arg("energy_model") != "bridge_probe_batch" &&
         server_->arg("energy_model") != "bridge_probe_extended" &&
         server_->arg("energy_model") != "bridge_probe_positive_current" &&
         server_->arg("energy_model") != "bridge_inverse" &&
         !work_control)) {
      server_->send(400, "text/plain", "energy_model_invalid_reload_page"); return;
    }
    const bool negative_probe_batch_mode = server_->arg("energy_model") == "bridge_probe_batch";
    const bool negative_probe_extended_mode = server_->arg("energy_model") == "bridge_probe_extended";
    const bool positive_current_batch_mode = server_->arg("energy_model") == "bridge_probe_positive_current";
    const bool negative_probe_mode = server_->arg("energy_model") == "bridge_probe" ||
        negative_probe_batch_mode || negative_probe_extended_mode || positive_current_batch_mode;
    const bool energy_bridge_enabled = server_->arg("energy_model") != "quadratic";
    if (reverse_start && !walking_trial::supportsStartDirection(
            walking_trial::forRun(work_control, target_deg, input_peak_percent))) {
      server_->send(400, "text/plain", "reverse_start_requires_8deg_walking"); return;
    }
    if (work_control && brake_max_ms!=40) {
      server_->send(400,"text/plain","experiment_package_settings_invalid_reload_page"); return;
    }
    if ((negative_probe_mode && (!(positive_current_batch_mode ?
           autonomous_brake_limit::positiveCurrentBatch(brake_max_ms) : negative_probe_extended_mode ?
           autonomous_brake_limit::extendedBatch(brake_max_ms) : negative_probe_batch_mode ?
           autonomous_brake_limit::batch(brake_max_ms) : autonomous_brake_limit::probe(brake_max_ms)) ||
         target_deg != 8.0f || input_current_mA != 300 || peak_adaptation_enabled)) ||
        (!negative_probe_mode && energy_bridge_enabled && brake_max_ms != 0 &&
         !((server_->arg("energy_model") == "bridge_inverse" && brake_max_ms == 25 ||
            work_control && brake_max_ms == 40) &&
           work_target_policy::packageAllowed(target_deg,brake_max_ms,input_current_mA,peak_adaptation_enabled))) ||
        (!energy_bridge_enabled && !autonomous_brake_limit::quadratic(brake_max_ms))) {
      server_->send(400, "text/plain", "experiment_package_settings_invalid_reload_page"); return;
    }
    const bool ok = offline_.queue(millis());
    if (ok) {
      updateExportPriority();
      start_target_deg_ = target_deg;
      start_input_peak_percent_ = input_peak_percent;
      start_input_current_mA_ = input_current_mA;
      start_brake_max_ms_ = brake_max_ms;
      start_peak_adaptation_enabled_ = peak_adaptation_enabled;
      start_energy_bridge_enabled_ = energy_bridge_enabled;
      start_negative_probe_mode_ = negative_probe_mode;
      start_reverse_ = reverse_start;
      start_observed_ = start_submitted_ = cancel_sent_ = false;
      RuntimeDiag::setRunActive(true);
    }
    server_->send(ok ? 202 : 409, "text/plain", ok ? "offline_run_queued" : "command_busy");
  } else {
    const bool ok = control_->request(cmd);
    // Only this HTTP owner can start an export, and Building was excluded
    // above. A refused Clear must leave the download token usable.
    if (ok && cmd == RunControlWorker::Command::Clear) {
      http_stall_.clear();
      export_->reset();
      recovery_.startRun();
      updateExportPriority();
    }
    server_->send(ok ? 202 : 409, "text/plain", ok ? "command_queued" : "command_busy");
  }
}
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
void WebUi::cameraLatency() {
  if (deferCameraDiagnostics()) return;
  if(quietResponse())return;
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http,RuntimeDiag::Phase::HttpStatus);
  const auto latency=feet_->latencySnapshot();
#if defined(FOOT_STABLE40_V36) && FOOT_STABLE40_V36
  const uint64_t latency_snapshot_us=esp_timer_get_time();
#endif
  const auto foot=feet_->snapshot();const auto control=control_->snapshot();
  const auto command=control_->commandState();const auto rx=rw_camera_receive_stats();
  auto& json=status_json_;json.clear();
  if(!json.ok()){server_->send(503,"text/plain","status_buffer_unavailable");return;}
  json+="{\"build\":\"" RUNTIME_DIAGNOSTIC_BUILD_ID "\",\"boot_id\":"+String(boot_id_);
#if defined(FOOT_STABLE40_V36) && FOOT_STABLE40_V36
  char snapshot_time[48];snprintf(snapshot_time,sizeof(snapshot_time),",\"snapshot_us\":%llu",static_cast<unsigned long long>(latency_snapshot_us));json+=snapshot_time;
#endif
  json+=",\"running\":"+String(control.running?"true":"false")+",\"motor_mA\":"+String(control.motor_cmd_mA);
  json+=",\"command_submitted\":"+String(command.submitted)+",\"command_pending\":"+String(command.pending?"true":"false");
  json+=",\"captured_frames\":"+String(foot.captured_frames)+",\"short_frames\":"+String(rx.short_frames);
  json+=",\"event_drops\":"+String(rx.event_drops)+",\"scope\":\"first_control_receipts_boot_lifetime\",\"latency\":";
  latency.appendJson(json);
  json+=",\"status_requests\":"+String(latency_status_requests_)+",\"preview_requests\":"+String(latency_preview_requests_)+"}";
  if(!json.ok()){server_->send(503,"text/plain","status_buffer_overflow");return;}
  server_->sendHeader("Cache-Control","no-store");server_->send_P(200,"application/json",json.c_str(),json.length());
}
#endif
void WebUi::status() {
#if FOOT_PERIODIC_V38
  if (offline_.busy()) {
    const auto s = control_->snapshot();
    String body = "{\"periodic_run\":true,\"state\":\"" + String(s.state_name) +
        "\",\"remaining_ms\":" + String(s.remaining_ms) + ",\"pitch_deg\":" + num(s.pitch_deg) +
        ",\"actual_mA\":" + String(s.actual_current_mA) + ",\"motor_mA\":" + String(s.motor_cmd_mA) +
        ",\"foot_periodic\":" + periodicFeet.liveJson()
#if WALKING_SMALL_STEP_AB
        + ",\"walking_profile\":\"" + String(walking_trial::name(s.walking_profile)) + "\""
#endif
#if WALKING_TURN_OBSERVER
        + gaitTurnField(s)
#endif
        + "}";
    server_->sendHeader("Cache-Control","no-store");
    server_->send(200,"application/json",body);
    return;
  }
#endif
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
  ++latency_status_requests_;
#endif
  if (quietResponse()) return;
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpStatus);
#if defined(FOOT_LIVE_STATUS_V35) && FOOT_LIVE_STATUS_V35
  const bool live = export_priority_active_ || server_->arg("view") == "live";
#else
  const bool live = export_priority_active_;
#endif
  const auto s = control_->snapshot(); const auto f = feet_->snapshot();
  const auto c = control_->commandState(); const auto e = export_->status();
  const bool fresh = s.heartbeat_us && static_cast<uint32_t>(micros() - s.heartbeat_us) < 500000;
  RuntimeDiag::phase(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpJson);
  auto& json=status_json_; json.clear();
  if (!json.ok()) { server_->send(503,"text/plain","status_buffer_unavailable"); return; }
  json += "{\"revision\":\"" RUNTIME_VERSION "\",\"state\":\"" + String(s.state_name) + "\"";
#if defined(FOOT_EARLY_TRIAL) && FOOT_EARLY_TRIAL
  json += ",\"diagnostic_build_id\":\"" RUNTIME_DIAGNOSTIC_BUILD_ID "\"";
#endif
  json += ",\"boot_id\":" + String(boot_id_);
  json += ",\"wifi_export_recovery\":true";
  json += ",\"export_priority_active\":" + String(export_priority_active_ ? "true" : "false");
  json += ",\"export_camera_parked\":" + String(feet_->exportParked() ? "true" : "false");
#if FOOT_PERIODIC_V38
  json += ",\"foot_periodic\":" + periodicFeet.liveJson();
#endif
#if WALKING_TURN_OBSERVER
  json += gaitTurnField(s);
#endif
#if defined(FOOT_LIVE_STATUS_V35) && FOOT_LIVE_STATUS_V35
  json += ",\"live_status_supported\":true,\"status_view\":\"" + String(live?"live":"full") + "\"";
#endif
#if defined(FOOT_RECEIVE_DIAG_V30) && FOOT_RECEIVE_DIAG_V30
  if(!live) {
  const auto rx = rw_camera_receive_stats();
  const auto rx_frames = rw_camera_frame_ready_stats();
  json += ",\"camera_receive\":{\"scope\":\"boot_lifetime_independent_counters\",\"console_per_error\":false";
#define RW_RX_JSON(field) json += ",\"" #field "\":" + String(rx.field)
  RW_RX_JSON(events); RW_RX_JSON(eof_events); RW_RX_JSON(vsync_events);
  RW_RX_JSON(event_drops); RW_RX_JSON(short_frames); RW_RX_JSON(last_short_bytes);
  RW_RX_JSON(last_vsync_delay_us); RW_RX_JSON(max_vsync_delay_us);
  RW_RX_JSON(max_eof_delay_us); RW_RX_JSON(events_over_1ms); RW_RX_JSON(events_over_4ms);
  RW_RX_JSON(short_start_delay_us); RW_RX_JSON(full_start_delay_us);
  RW_RX_JSON(max_copy_us); RW_RX_JSON(max_offer_us);
#undef RW_RX_JSON
  json += ",\"early_frames\":" + String(rx_frames.early_frames);
  json += ",\"last_full_age_us\":" + String(rx_frames.last_full_age_us) + "}";
  }
#endif
  const auto reset = RuntimeDiag::resetSnapshot();
  json += ",\"reset\":{\"reason\":" + String(reset.reason) + ",\"name\":\"" + String(reset.name);
  json += "\",\"previous_export_valid\":" + String(reset.previous_export_valid ? "true" : "false");
  json += ",\"previous_export_phase\":" + String(reset.previous_export_phase);
  json += ",\"previous_export_bytes\":" + String(reset.previous_export_bytes) + "}";
  json += ",\"network\":{\"phase\":\"" + String(offline_.name()) + "\",\"last_error\":\"" + String(offline_.error()) + "\"}";
  json += ",\"usb_diagnostics\":" + String(RuntimeDiag::enabled() ? "true" : "false");
  json += ",\"running\":" + String(s.running ? "true" : "false");
  json += ",\"ready\":" + String(work_start_policy::ready(s.ready,fresh,s.imu_ok,s.roller_ok,export_->ready()) ? "true" : "false");
  json += ",\"controller_fresh\":" + String(fresh ? "true" : "false");
  json += ",\"run_id\":" + String(s.run_id) + ",\"samples\":" + String(s.sample_count);
  json += ",\"remaining_ms\":" + String(s.remaining_ms) + ",\"elapsed_ms\":" + String(s.measure_elapsed_ms);
  json += ",\"pitch_deg\":" + num(s.pitch_deg) + ",\"rate_dps\":" + num(s.rate_dps);
  json += ",\"mekf\":" + mekfAttitudeJson(s.mekf_attitude, micros(), s.imu_ok);
#if WALKING_STEP_ENERGY
  if (s.walking_profile == walking_trial::Profile::StepEnergy) {
    json += ",\"steering\":{\"profile\":\"";
    json += walking_trial::name(s.walking_profile);
    json += "\",\"enabled\":true,\"feedback_enabled\":true,\"heading_enabled\":true,\"response_check_enabled\":false}";
  } else
#endif
  {
    json += ",\"steering\":{\"profile\":\"disabled\",\"enabled\":false,\"feedback_enabled\":false,\"heading_enabled\":false,\"response_check_enabled\":false,\"delta_deg\":0}";
  }
#if WALKING_SMALL_STEP_AB
  json += ",\"walking_profile\":\"" + String(walking_trial::name(s.walking_profile)) + "\"";
#endif
  json += ",\"target_deg\":" + num(s.target_deg);
  json += ",\"input_peak_percent\":" + num(s.input_peak_percent);
  json += ",\"input_current_mA\":" + String(s.input_current_mA);
  json += ",\"brake_max_ms\":" + String(s.brake_max_ms);
  json += ",\"peak_adaptation_enabled\":" + String(s.peak_adaptation_enabled ? "true" : "false");
  json += ",\"energy_model\":\"" + String(s.energy_bridge_enabled && !s.negative_probe_mode &&
      s.brake_max_ms == 40 ? "work_control" : s.energy_bridge_enabled && !s.negative_probe_mode &&
      s.brake_max_ms == 25 ? "bridge_inverse" : s.negative_probe_mode ?
      (autonomous_brake_limit::positiveCurrentBatch(s.brake_max_ms) ? "bridge_probe_positive_current" :
       autonomous_brake_limit::extendedBatch(s.brake_max_ms) ? "bridge_probe_extended" :
       autonomous_brake_limit::batch(s.brake_max_ms) ? "bridge_probe_batch" : "bridge_probe") :
      (s.energy_bridge_enabled ? "bridge" : "quadratic")) + "\"";
  json += ",\"upright_reference\":{\"valid\":" + String(upright_reference::valid(s.upright_reference) ? "true" : "false");
  json += ",\"abs_pitch_deg\":" + num(upright_reference::valid(s.upright_reference) ? s.upright_reference.pitch_deg : NAN);
  json += ",\"relative_pitch_deg\":" + num(upright_reference::relative(s.mekf_attitude.pitch_deg, s.upright_reference));
  json += ",\"revision\":" + String(s.upright_reference.revision) + ",\"samples\":" + String(s.upright_reference.samples);
  json += ",\"spread_deg\":" + num(s.upright_reference.spread_deg);
  json += ",\"capturing\":" + String(s.upright_reference_capturing ? "true" : "false");
  json += ",\"capture_samples\":" + String(s.upright_reference_capture_samples) + "}";
  const bool cg_valid=lateral_cg::matchesAbsolute(s.lateral_cg);
  const float cg_mm=s.adaptive_cg.enabled ? s.adaptive_cg.shift_mm : cg_valid ? s.lateral_cg.shift_mm : 0.f;
  const lateral_energy::Geometry cg_geometry;
  json += ",\"lateral_cg\":{\"valid\":" + String(cg_valid ? "true" : "false") +
      ",\"automatic\":true,\"pairs\":" + String(s.adaptive_cg.pairs) +
      ",\"updates\":" + String(s.adaptive_cg.updates) +
      ",\"common_bias_mj\":" + num(s.adaptive_cg.enabled ? s.adaptive_cg.common_bias_mj : 0.f) +
      ",\"shift_mm\":" + num(cg_mm) + ",\"source\":" + String(s.lateral_cg.source) +
      ",\"capturing\":" + String(s.equilibrium_capturing ? "true" : "false") +
      ",\"positive_target_mj\":" + num(1000.f*lateral_cg::potential(cg_geometry,s.target_deg,cg_mm)) +
      ",\"negative_target_mj\":" + num(1000.f*lateral_cg::potential(cg_geometry,-s.target_deg,cg_mm)) + "}";
  json += ",\"motor_mA\":" + String(s.motor_cmd_mA) + ",\"actual_mA\":" + String(s.actual_current_mA);
  json += ",\"battery_mV\":" + String(s.battery_mV);
  json += ",\"imu_ok\":" + String(s.imu_ok ? "true" : "false") + ",\"roller_ok\":" + String(s.roller_ok ? "true" : "false");
  json += ",\"led\":" + String(s.led_state) + ",\"sync_event_id\":" + String(s.sync_event_id);
  json += ",\"downloadable\":" + String(s.downloadable ? "true" : "false");
  json += ",\"last_error\":\"" + String(s.last_error) + "\"";
  json += ",\"command\":{\"submitted\":" + String(c.submitted) + ",\"completed\":" + String(c.completed);
  json += ",\"pending\":" + String(c.pending ? "true" : "false") + ",\"ok\":" + String(c.ok ? "true" : "false");
  json += ",\"result\":\"" + String(c.result) + "\"}";
  json += ",\"export_worker_ready\":" + String(export_->ready() ? "true" : "false");
  json += ",\"export_phase\":\"" + String(phase(e.phase)) + "\"";
#if defined(FOOT_SUPPORT_TRANSFER) && FOOT_SUPPORT_TRANSFER
  const uint64_t foot_now=esp_timer_get_time();
  const auto foot_reason=foot_support_start::reason(f,foot_now);
  json += ",\"foot_control_required\":true,\"foot_control_ready\":" + String(foot_reason==foot_support_start::Reason::Ready?"true":"false");
  json += ",\"foot_control_reason\":\"" + String(foot_support_start::name(foot_reason)) + "\"";
  json += ",\"foot_control_frame_age_ms\":" + String(f.latest.frame_us && foot_now>=f.latest.frame_us ? (foot_now-f.latest.frame_us)/1000.0 : -1.0,1);
#endif
  json += ",\"foot\":{\"available\":" + String(f.available ? "true" : "false");
#if GRID_LINE_TRIAL
  json += ",\"black_band_width_px\":" + num(f.grid.view.period);
  json += ",\"grid_us\":" + String(f.grid.processing_us);
  json += ",\"grid_sequence\":" + String(f.grid.sequence);
  json += ",\"grid_age_ms\":" + String(f.grid.frame_us && foot_now>=f.grid.frame_us ?
      (foot_now-f.grid.frame_us)/1000.0 : -1.0,1);
#endif
  json += ",\"detector\":\"" + String(appcfg::kWhiteDetectorRevision) + "\"";
  json += ",\"worker_core\":" + String(FootObserver::kTaskCore) + ",\"worker_priority\":" + String(FootObserver::kTaskPriority);
  json += ",\"range\":" + footRangeDiagnosticsJson(live);
  if(!live) json += ",\"calibration\":" + footCalibrationDiagnosticsJson();
  json += ",\"zero_ready\":" + String(f.zero_ready ? "true" : "false") + ",\"zero_samples\":" + String(f.zero_samples);
  json += ",\"zero_reason\":\"" + String(footZeroReasonName(f.zero_reason)) + "\"";
  json += ",\"preview_available\":" + String(!export_priority_active_ && f.preview_available && preview_buffer_ ? "true" : "false");
  json += ",\"right_zero_x\":" + num(f.right_zero) + ",\"left_zero_x\":" + num(f.left_zero);
  json += ",\"right_x\":" + num(f.latest.right_x) + ",\"left_x\":" + num(f.latest.left_x);
  json += ",\"right_deg\":" + num(f.latest.right_deg) + ",\"left_deg\":" + num(f.latest.left_deg);
  json += ",\"right_scan_y\":" + num(f.latest.right_scan_y) + ",\"left_scan_y\":" + num(f.latest.left_scan_y);
  json += ",\"right_contrast\":" + num(f.latest.right_contrast) + ",\"left_contrast\":" + num(f.latest.left_contrast);
  json += ",\"right_weight\":" + num(f.latest.right_weight) + ",\"left_weight\":" + num(f.latest.left_weight);
  json += ",\"right_reason\":\"" + String(markerDetectionReasonName(f.latest.right_reason)) + "\"";
  json += ",\"left_reason\":\"" + String(markerDetectionReasonName(f.latest.left_reason)) + "\"";
  json += ",\"right_templates\":" + String(f.latest.right_templates) + ",\"left_templates\":" + String(f.latest.left_templates);
  json += ",\"right_candidates\":" + String(f.latest.right_candidates) + ",\"left_candidates\":" + String(f.latest.left_candidates);
  json += ",\"right_ambiguity\":" + num(f.latest.right_ambiguity) + ",\"left_ambiguity\":" + num(f.latest.left_ambiguity);
  json += ",\"right_valid\":" + String(f.latest.right_valid ? "true" : "false");
  json += ",\"left_valid\":" + String(f.latest.left_valid ? "true" : "false");
  json += ",\"right_in_range\":" + String(f.latest.right_in_range ? "true" : "false");
  json += ",\"left_in_range\":" + String(f.latest.left_in_range ? "true" : "false");
#if defined(WALKING_RETURN_ENERGY) && WALKING_RETURN_ENERGY
  const auto right_range=foot_control_range::assess(f.latest.right_x,true);
  const auto left_range=foot_control_range::assess(f.latest.left_x,false);
  json += ",\"control_extension_deg\":" + num(foot_control_range::kExtensionDeg);
  json += ",\"right_control_range_ok\":" + String(f.latest.right_valid && foot_control_range::allows(f.latest.right_in_range,f.latest.right_x,true)?"true":"false");
  json += ",\"left_control_range_ok\":" + String(f.latest.left_valid && foot_control_range::allows(f.latest.left_in_range,f.latest.left_x,false)?"true":"false");
  json += ",\"right_extrapolation_deg\":" + num(right_range.extension_deg) + ",\"left_extrapolation_deg\":" + num(left_range.extension_deg);
#endif
  json += ",\"age_ms\":" + String(f.latest.delivered_us ? (esp_timer_get_time() - f.latest.delivered_us) / 1000.0 : -1.0, 1);
  json += ",\"processing_us\":" + String(f.latest.processing_us);
  json += ",\"processing_max_us\":" + String(f.processing_max_us);
#if defined(FOOT_LOW_LATENCY_V20) && FOOT_LOW_LATENCY_V20
  const uint64_t foot_clock=esp_timer_get_time();
  json+=",\"pipeline_revision\":\"sparse_cached_rows_double_buffer_v20\"";
#if defined(FOOT_WORKER26_V34) && FOOT_WORKER26_V34
  json+=",\"target_fps\":"+String(1000000.f/foot_fast_policy::kWorkerPeriodUs,4);
#elif defined(FOOT_SPEED_V22) && FOOT_SPEED_V22
  json+=",\"target_fps\":30";
#else
  json+=",\"target_fps\":25";
#endif
  json+=",\"frame_age_ms\":"+String(f.latest.frame_us && foot_clock>=f.latest.frame_us?(foot_clock-f.latest.frame_us)/1000.0:-1.0,1);
  json+=",\"ready_age_ms\":"+String(f.latest.ready_us && foot_clock>=f.latest.ready_us?(foot_clock-f.latest.ready_us)/1000.0:-1.0,1);
  json+=",\"driver_delivery_ms\":"+String(f.latest.timestamp_valid && f.latest.delivered_us>=f.latest.frame_us?(f.latest.delivered_us-f.latest.frame_us)/1000.0:-1.0,2);
  json+=",\"frame_to_ready_ms\":"+String(f.latest.timestamp_valid && f.latest.ready_us>=f.latest.frame_us?(f.latest.ready_us-f.latest.frame_us)/1000.0:-1.0,2);
  json+=",\"buffer_hold_us\":"+String(f.latest.released_us>=f.latest.delivered_us?static_cast<uint32_t>(f.latest.released_us-f.latest.delivered_us):0);
  json+=",\"recognition_us\":"+String(f.latest.recognition_us)+",\"recognition_max_us\":"+String(f.recognition_max_us);
  json+=",\"row_copy_us\":"+String(f.latest.row_copy_us)+",\"row_cache_used\":"+String(f.latest.row_cache_used?"true":"false");
  json+=",\"row_cache_ready\":"+String(f.row_cache_ready?"true":"false")+",\"control_poll_ms\":"+String(foot_fast_policy::kControlPollMs);
  json+=",\"row_cache_internal\":"+String(f.row_cache_internal?"true":"false");
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  json+=",\"hot_scratch_internal\":"+String(f.hot_scratch_internal?"true":"false");
#endif
#endif
  json += ",\"sequence\":" + String(f.latest.sequence);
#if defined(FOOT_ROW_OVERLAP_V24) && FOOT_ROW_OVERLAP_V24
  if(!live) {
  const auto overlap=rw_camera_overlap_stats();
  json+=",\"upper_prepare_us\":"+String(f.latest.upper_prepare_us)+",\"upper_overlap_used\":"+String(f.latest.upper_overlap_used?"true":"false");
  json+=",\"upper_attempts\":"+String(f.upper_attempts)+",\"upper_hits\":"+String(f.upper_hits)+",\"upper_misses\":"+String(f.upper_misses);
#if defined(FOOT_NATIVE_STREAM_V26) && FOOT_NATIVE_STREAM_V26
  json+=",\"lower_prepare_us\":"+String(f.lower_prepare_us)+",\"lower_overlap_used\":"+String(f.lower_overlap_used?"true":"false");
  json+=",\"lower_attempts\":"+String(f.lower_attempts)+",\"lower_hits\":"+String(f.lower_hits)+",\"lower_misses\":"+String(f.lower_misses);
  json+=",\"lower_templates_before_delivery\":"+String(f.lower_templates_before_delivery);
  const auto lower_overlap=rw_camera_lower_overlap_stats();
  json+=",\"lower_offered\":"+String(lower_overlap.offered)+",\"lower_busy\":"+String(lower_overlap.busy)+",\"lower_replaced\":"+String(lower_overlap.replaced);
#endif
  json+=",\"upper_offered\":"+String(overlap.offered)+",\"upper_busy\":"+String(overlap.busy)+",\"upper_replaced\":"+String(overlap.replaced);
  }
#endif
  json += ",\"frame_valid\":" + String(f.latest.frame_valid ? "true" : "false");
  json += ",\"frame_timestamp_valid\":" + String(f.latest.timestamp_valid ? "true" : "false");
#if (defined(FOOT_CAPTURE_V23) && FOOT_CAPTURE_V23) || (defined(FOOT_RECEIPT_AUDIT) && FOOT_RECEIPT_AUDIT)
  const bool received=f.latest.timestamp_valid && f.latest.control_observed_us>=f.latest.ready_us && f.latest.ready_us>=f.latest.frame_us && f.latest.frame_us;
  json += ",\"driver_to_control_ms\":" + String(received?(f.latest.control_observed_us-f.latest.frame_us)/1000.0:-1.0,3);
  json += ",\"ready_to_control_ms\":" + String(received?(f.latest.control_observed_us-f.latest.ready_us)/1000.0:-1.0,3);
#endif
  json += ",\"fps\":" + num(f.fps) + ",\"frames\":" + String(f.count);
  json += ",\"captured_frames\":" + String(f.captured_frames);
  json += ",\"right_marker_failures\":" + String(f.right_marker_failures);
  json += ",\"left_marker_failures\":" + String(f.left_marker_failures);
  json += ",\"failures\":" + String(f.frame_failures) + ",\"overflow\":" + String(f.overflow ? "true" : "false") + "}";
  json += ",\"upright\":{\"stable\":" + String(s.upright_stable ? "true" : "false");
  json += ",\"error_deg\":" + num(s.upright_error_deg) + ",\"accel_g\":" + num(s.accel_norm_g);
  json += ",\"pitch_error_deg\":" + num(s.upright_pitch_error_deg);
  json += ",\"gyro_dps\":" + num(s.gyro_norm_dps) + "}";
  if(!live) {
  const auto camera = feet_->cameraSnapshot();
  const auto h = control_->healthSnapshot();
  json += ",\"camera\":{\"initialized\":" + String(camera.camera_ok ? "true" : "false");
  json += ",\"error\":\"" + String(camera.error) + "\"";
  json += ",\"sensor_pid\":" + String(camera.sensor_pid);
  json += ",\"speed_profile\":{\"stage\":\"" + String(camera.speed_profile.stage) + "\"";
  json += ",\"applied\":" + String(camera.speed_profile.applied ? "true" : "false");
  json += ",\"settle_wait_ms\":" + String(camera.speed_profile.settle_wait_ms);
  json += ",\"register\":" + String(camera.speed_profile.reg);
  json += ",\"expected\":" + String(camera.speed_profile.expected);
  json += ",\"actual\":" + String(camera.speed_profile.actual) + "}";
#if defined(FOOT_NATIVE_SKIP_V25) && FOOT_NATIVE_SKIP_V25
  json += ",\"native_profile\":{\"stage\":\"" + String(camera.native_profile.stage) + "\"";
  json += ",\"applied\":" + String(camera.native_profile.applied?"true":"false");
  json += ",\"register\":" + String(camera.native_profile.reg);
  json += ",\"expected\":" + String(camera.native_profile.expected);
  json += ",\"actual\":" + String(camera.native_profile.actual);
  json += ",\"page0_restored\":" + String(camera.native_profile.page0_restored?"true":"false");
  json += ",\"orientation\":" + String(camera_native_skip_profile::kOrientation);
  json += ",\"hblank\":" + String(camera_native_skip_profile::kHorizontalBlank);
  json += ",\"raw_height\":236,\"logical_height\":240,\"raw_y_offset\":-2}";
  json += ",\"queued_frame_discards\":" + String(rw_camera_native_stale_discard_count());
#endif
  json += ",\"receiver_active\":" + String(camera.receiver_active ? "true" : "false");
  json += ",\"xclk_active\":" + String(camera.xclk_active ? "true" : "false");
  json += ",\"xclk_hz\":" + String(camera.xclk_hz);
  json += ",\"capture_us\":" + String(camera.last_capture_us) + ",\"max_capture_us\":" + String(camera.max_capture_us);
  json += ",\"driver_task_core\":" + String(camera.cam_task_core);
  json += ",\"driver_task_priority\":" + String(camera.cam_task_effective_priority) + "}";
  RuntimeDiag::phase(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpMemory);
  const auto memory = RuntimeDiag::memorySnapshot();
  json += ",\"memory\":{\"sampled_ms\":" + String(memory.at_ms);
  json += ",\"sampled\":" + String(memory.at_ms ? "true" : "false");
  json += ",\"internal_free\":" + String(memory.internal_free);
  json += ",\"internal_min_free\":" + String(memory.internal_min);
  json += ",\"internal_largest\":" + String(memory.largest);
  json += ",\"dma_free\":" + String(memory.dma_free);
  json += ",\"psram_free\":" + String(memory.psram_free) + "}";
  RuntimeDiag::phase(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpJson);
  json += ",\"control\":{\"steps\":" + String(h.steps);
  json += ",\"sample_deadline_over\":" + String(h.sample_deadline_over);
  json += ",\"sample_deadline_max_us\":" + String(h.sample_deadline_max_us);
  json += ",\"runner_deadline_over\":" + String(h.runner_deadline_over) + "}";
  }
  json += "}";
  if (!json.ok()) { server_->send(503,"text/plain","status_buffer_overflow"); return; }
  server_->sendHeader("Cache-Control", "no-store");
  server_->send_P(200, "application/json", json.c_str(), json.length());
}
void WebUi::manifest() {
#if FOOT_PERIODIC_V38
  if (quietResponse()) return;
#endif
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpManifest);
  const auto s = export_->status();
  if (s.phase == ImmutableExport::Phase::Building || s.phase == ImmutableExport::Phase::Ready) {
    recovery_.exportContact(millis());
    updateExportPriority();
  }
  char body[896];
  snprintf(body, sizeof(body),
      "{\"phase\":\"%s\",\"token\":\"%s\",\"bytes\":%lu,\"hashed_bytes\":%lu,\"crc32\":%lu,"
      "\"chunk_bytes\":%u,\"chunks_per_response\":%u,\"stream_chunks\":%u,\"stream_window_chunks\":%u,\"filename\":\"%s\",\"error\":\"%s\",\"boot_id\":%lu,\"run_id\":%u,\"metadata_bytes\":%lu,"
      "\"completion_ack\":true,\"wifi_recovery_count\":%lu,\"export_http_recovery_count\":%lu,\"compression_stack_min_bytes\":%lu,"
      "\"export_priority_active\":%s,\"export_camera_parked\":%s,\"export_camera_released_bytes\":%lu,"
      "\"export_memory\":{\"sampled_ms\":%lu,\"internal_free\":%lu,\"internal_min_free\":%lu,\"internal_largest\":%lu}}",
      phase(s.phase), s.token, static_cast<unsigned long>(s.bytes), static_cast<unsigned long>(s.hashed_bytes),
      static_cast<unsigned long>(s.crc), static_cast<unsigned>(export_protocol::kChunkBytes),
      static_cast<unsigned>(export_protocol::kChunksPerResponse), static_cast<unsigned>(export_protocol::kStreamChunks),
      static_cast<unsigned>(export_protocol::kPreferredStreamChunks), s.filename, s.error,
      static_cast<unsigned long>(boot_id_), static_cast<unsigned>(s.run_id), static_cast<unsigned long>(s.metadata_bytes),
      static_cast<unsigned long>(wifi_restart_.count()),
      static_cast<unsigned long>(recovery_.listenerRecoveryCount()),
      static_cast<unsigned long>(s.compression_stack_min_bytes),
      export_priority_active_ ? "true" : "false",
      feet_->exportParked() ? "true" : "false",
      static_cast<unsigned long>(feet_->exportRowBytesReleased()),
      static_cast<unsigned long>(millis()),
      static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)),
      static_cast<unsigned long>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)),
      static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL)));
  server_->sendHeader("Cache-Control", "no-store"); server_->send(200, "application/json", body);
}
static bool unsignedArg(const String& text, uint32_t& value) {
  if (!text.length() || text.length() > 10) return false;
  uint64_t n = 0;
  for (size_t i = 0; i < text.length(); ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    n = n * 10 + text[i] - '0'; if (n > UINT32_MAX) return false;
  }
  value = static_cast<uint32_t>(n); return true;
}
void WebUi::confirmExport() {
  const auto s = export_->status();
  uint32_t crc, run;
  const bool ok = unsignedArg(server_->arg("crc32"), crc) && unsignedArg(server_->arg("run_id"), run) &&
      ExportTransportRecovery::matchesCompletion(s.phase == ImmutableExport::Phase::Ready, s.token, s.crc,
          s.run_id, server_->arg("token").c_str(), crc, run);
  if (ok) {
    recovery_.downloadComplete();
    updateExportPriority();
  }
  server_->send(ok ? 200 : 409, "text/plain", ok ? "confirmed" : "export_identity_mismatch");
}
bool WebUi::reserveChunkBuffer() {
  // Only the HTTP task uses this packet. lwIP copies its bytes into the send queue.
  if (!chunk_buffer_) chunk_buffer_ = static_cast<uint8_t*>(ps_malloc(export_protocol::kChunkBytes + 16));
  return chunk_buffer_ != nullptr;
}
bool WebUi::makeExportPacket(const char* token, uint32_t offset, uint32_t length) {
  if (!export_->chunk(token, offset, length, chunk_buffer_ + 16)) return false;
  const uint32_t header[] = {export_protocol::kChunkMagic, offset, length,
      export_protocol::crc32(0, chunk_buffer_ + 16, length)};
  memcpy(chunk_buffer_, header, sizeof(header));
  return true;
}

bool WebUi::sendCompressedWindow(const char* token, uint32_t offset, uint32_t length, const char*& reason) {
  const uint32_t plain = export_protocol::packetBytes(length);
  using Codec = tdefl_compressor;
  // A sealed export already owns a large PSRAM allocation. Its unused suffix
  // often holds both buffers even when no comparably large free block exists.
  auto* storage = static_cast<uint8_t*>(export_->transferWorkspace(token, sizeof(Codec) + plain, alignof(Codec)));
  uint8_t* encoded = nullptr;
  std::unique_ptr<void, decltype(&free)> codec_allocation(nullptr, free), output_allocation(nullptr, free);
  const bool both_in_tail = storage != nullptr;
  if (storage) {
    encoded = storage + sizeof(Codec);
  } else {
    storage = static_cast<uint8_t*>(export_->transferWorkspace(token, sizeof(Codec), alignof(Codec)));
    if (!storage) {
      codec_allocation.reset(ps_malloc(sizeof(Codec)));
      storage = static_cast<uint8_t*>(codec_allocation.get());
      encoded = static_cast<uint8_t*>(export_->transferWorkspace(token, plain, 1));
    }
    if (storage && !encoded) {
      output_allocation.reset(ps_malloc(plain));
      encoded = static_cast<uint8_t*>(output_allocation.get());
    }
  }
  if (!storage || !encoded) { reason = "no_workspace"; return false; }
  Codec* codec = new (storage) Codec;
  size_t used = 0;
  if (!export_->runCompression(token, [&]() {
    used = export_gzip::encode(*codec, encoded, plain, chunk_buffer_, offset, length,
        [&](uint32_t at, uint32_t n) { return makeExportPacket(token, at, n); }, &reason);
  })) { reason = "worker_unavailable"; return false; }
  if (!used) return false;
  codec_allocation.reset();
  server_->sendHeader("X-RWLOG-Gzip", both_in_tail ? "gzip_tail" : "gzip_heap");
  server_->sendHeader("Content-Encoding", "gzip");
  server_->setContentLength(used);
  server_->send(200, "application/octet-stream", "");
  if (server_->lastResponse() == BoundedWriteWebServer::Response::Complete)
    server_->sendContent(reinterpret_cast<const char*>(encoded), used);
  return true; // the HTTP response has already started
}

void WebUi::chunk() {
#if FOOT_PERIODIC_V38
  if (quietResponse()) return;
#endif
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpChunk);
  if (!reserveChunkBuffer()) { server_->send(503, "text/plain", "chunk_buffer_unavailable"); return; }
  uint32_t offset = 0, length = 0;
  const bool batch = server_->arg("batch") == "1";
  const bool stream = server_->arg("stream") == "1";
  const uint32_t chunkBytes = export_protocol::kChunkBytes;
  const uint32_t limit = chunkBytes * (stream ? export_protocol::kStreamChunks : batch ? export_protocol::kChunksPerResponse : 1);
  const auto info = export_->status();
  const String token = server_->arg("token");
  if (!unsignedArg(server_->arg("offset"), offset) || !unsignedArg(server_->arg("length"), length) ||
      info.phase != ImmutableExport::Phase::Ready || token != info.token ||
      !export_protocol::validRange(info.bytes, offset, length, limit)) {
    server_->send(409, "text/plain", "export_token_or_range_mismatch"); return;
  }
  recovery_.chunkRequested(millis(), offset);
  updateExportPriority();
  server_->beginExportResponse();
  server_->sendHeader("Cache-Control", "no-store");
  const uint32_t end = offset + length;
  if (stream) {
    server_->sendHeader("Vary", "Accept-Encoding");
    const String accept = server_->header("Accept-Encoding");
    const auto encoding = runtime_page::selectEncoding(accept.c_str());
    const char* reason = "identity_not_negotiated";
    if (encoding == runtime_page::Encoding::Gzip && sendCompressedWindow(token.c_str(), offset, length, reason)) {
      if (server_->lastResponse() == BoundedWriteWebServer::Response::Complete) recovery_.chunkServed(millis(), end);
      return;
    }
    server_->sendHeader("X-RWLOG-Gzip", reason);
    if (runtime_page::selectEncoding(accept.c_str(), false) == runtime_page::Encoding::Unacceptable) {
      server_->send(406, "text/plain", "unsupported_encoding"); return;
    }
  }
  server_->setContentLength(export_protocol::packetBytes(length));
  server_->send(200, "application/octet-stream", "");
  // Keep the same validated 4 KiB packets and PSRAM buffer for old and new clients.
  while (length && server_->lastResponse() == BoundedWriteWebServer::Response::Complete) {
    const uint32_t n = length < chunkBytes ? length : chunkBytes;
    if (!makeExportPacket(token.c_str(), offset, n)) { server_->client().stop(); return; }
    server_->sendContent(reinterpret_cast<const char*>(chunk_buffer_), n + 16);
    offset += n;
    length -= n;
  }
  if (server_->lastResponse() == BoundedWriteWebServer::Response::Complete) recovery_.chunkServed(millis(), end);
}

bool WebUi::previewAllowed() const {
  return !offline_.busy() && !control_->snapshot().running && !control_->commandState().pending &&
         export_->status().phase != ImmutableExport::Phase::Building;
}
static String previewMarkerJson(const WhiteMarkerObservation& m) {
  String s;
  s = "{\"valid\":" + String(m.valid ? "true" : "false");
  s += ",\"reason\":\"" + String(markerDetectionReasonName(m.reason)) + "\"";
  s += ",\"x\":" + num(m.center_x_px) + ",\"scan_y\":" + num(m.center_y_px);
  s += ",\"width\":" + String(m.bright_width_px) + ",\"contrast\":" + num(m.peak_contrast);
  s += ",\"weight\":" + num(m.weight_sum) + ",\"candidates\":" + String(m.candidate_count);
  s += ",\"ambiguity_ratio\":" + num(m.ambiguity_ratio);
  s += ",\"alternate_x\":" + num(m.alternate_x_px) + ",\"alternate_y\":" + num(m.alternate_y_px) + "}";
  return s;
}
void WebUi::previewCapture() {
  if (deferCameraDiagnostics()) return;
#if defined(FOOT_HISTOGRAM_V32) && FOOT_HISTOGRAM_V32
  ++latency_preview_requests_;
#endif
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpManifest);
  if (!previewAllowed()) { server_->send(409, "text/plain", "preview_requires_idle"); return; }
  FootPreviewInfo p;
  if (!preview_buffer_ || !feet_->copyPreview(preview_buffer_, p)) {
    server_->send(503, "text/plain", "preview_frame_unavailable"); return;
  }
  // HTTP owns this frozen copy until the next capture request. Subsequent
  // camera frames cannot change bytes or metadata during chunked transfer.
  if (++preview_token_ == 0) ++preview_token_;
  const uint32_t crc = export_protocol::crc32(0, preview_buffer_, FootObserver::kPreviewBytes);
  String json; json.reserve(4100);
  json = "{\"revision\":\"" RUNTIME_VERSION "\",\"format\":\"gray8\",\"width\":160,\"height\":120,";
  json += "\"source_width\":320,\"source_height\":240,\"bytes\":" + String(FootObserver::kPreviewBytes);
  json += ",\"token\":" + String(preview_token_) + ",\"crc32\":" + String(crc);
  json += ",\"sequence\":" + String(p.frame.sequence) + ",\"run_id\":" + String(p.frame.run_id);
  json += ",\"boot_id\":" + String(boot_id_) + ",\"state_id\":" + String(p.frame.state_id);
  char timestamp[24];
  snprintf(timestamp, sizeof(timestamp), "%llu", static_cast<unsigned long long>(p.frame.frame_us));
  json += ",\"frame_us\":" + String(timestamp);
  snprintf(timestamp, sizeof(timestamp), "%llu", static_cast<unsigned long long>(p.frame.delivered_us));
  json += ",\"delivered_us\":" + String(timestamp);
  json += ",\"age_ms\":" + String((esp_timer_get_time() - p.frame.delivered_us) / 1000.0, 1);
  json += ",\"timestamp_valid\":" + String(p.frame.timestamp_valid ? "true" : "false");
  json += ",\"zero_ready\":" + String(p.frame.zero_ready ? "true" : "false");
  json += ",\"zero_reason\":\"" + String(footZeroReasonName(p.frame.zero_reason)) + "\"";
  json += ",\"zero_samples\":" + String(p.zero_samples);
  json += ",\"right_zero_x\":" + num(p.right_zero) + ",\"left_zero_x\":" + num(p.left_zero);
  json += ",\"right_deg\":" + num(p.frame.right_deg) + ",\"left_deg\":" + num(p.frame.left_deg);
  json += ",\"right_valid\":" + String(p.frame.right_valid ? "true" : "false");
  json += ",\"left_valid\":" + String(p.frame.left_valid ? "true" : "false");
  json += ",\"right_in_range\":" + String(p.frame.right_in_range ? "true" : "false");
  json += ",\"left_in_range\":" + String(p.frame.left_in_range ? "true" : "false");
  json += ",\"range\":" + footRangeDiagnosticsJson();
  json += ",\"calibration\":" + footCalibrationDiagnosticsJson();
  json += ",\"mekf\":" + mekfAttitudeJson(p.mekf_attitude, micros(), p.imu_ok);
  json += ",\"mekf_time_semantics\":\"control_snapshot_at_frame_delivery_not_exposure\"";
  json += ",\"right\":" + previewMarkerJson(p.right) + ",\"left\":" + previewMarkerJson(p.left) + "}";
  server_->sendHeader("Cache-Control", "no-store"); server_->send(200, "application/json", json);
}
void WebUi::previewChunk() {
  if (deferCameraDiagnostics()) return;
  RuntimeDiag::Scope diagnostic(RuntimeDiag::Lane::Http, RuntimeDiag::Phase::HttpChunk);
  if (!reserveChunkBuffer()) { server_->send(503, "text/plain", "chunk_buffer_unavailable"); return; }
  uint32_t token = 0, offset = 0, length = 0;
  if (!previewAllowed() || !preview_buffer_ || !preview_token_ ||
      !unsignedArg(server_->arg("token"), token) || token != preview_token_ ||
      !unsignedArg(server_->arg("offset"), offset) || !unsignedArg(server_->arg("length"), length) ||
      !export_protocol::validRange(FootObserver::kPreviewBytes, offset, length, export_protocol::kChunkBytes)) {
    server_->send(409, "text/plain", "preview_token_or_range_mismatch"); return;
  }
  memcpy(chunk_buffer_ + 16, preview_buffer_ + offset, length);
  const uint32_t header[] = {export_protocol::kChunkMagic, offset, length,
      export_protocol::crc32(0, chunk_buffer_ + 16, length)};
  memcpy(chunk_buffer_, header, 16);
  server_->sendHeader("Cache-Control", "no-store");
  server_->setContentLength(length + 16); server_->send(200, "application/octet-stream", "");
  server_->sendContent(reinterpret_cast<const char*>(chunk_buffer_), length + 16);
}
