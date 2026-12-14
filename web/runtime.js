'use strict';
const $ = id => document.getElementById(id);
let previewRunning = false, previewEvidence = null;
let poseRunning = false, poseCancelled = false, poseSession = null, poseSaved = false;
let latest = null, lastSeen = 0, refreshInFlight = false, commandInFlight = false;
let lastPeriodicStatusAt = 0, lastStatusFailure = null;
let diagnosticInFlight = false;
let transferRunning = false, cancelTransfer = false, completedFile = null, completedName = '', completedFoot = null;
let transferAbort = null, transferDiagnostic = null, pendingExportPause = null;
const exportPolicy = {requestTimeoutMs:8000, promptWindowMs:2000, chunkIdleMs:4000, packetWaitMs:8000, maxAttempts:5, buildWaitMs:120000, pollMs:500};
let wheelWorkReport = null;
function calculateWheelWork() {
  wheelWorkReport = null;
  try {
    if (!completedFile) throw Error('先にRWLOGを取得してください。');
    wheelWorkReport = WheelWorkAnalyzer.fromBytes(completedFile, {
      inertia:Number($('work-inertia').value), sign:Number($('work-sign').value)});
    $('work-result').textContent = completedName + '\n' + WheelWorkAnalyzer.describe(wheelWorkReport);
  } catch (error) { $('work-result').textContent = error.message; }
}
function saveWheelWorkCsv(kind) {
  if (!wheelWorkReport) { $('work-result').textContent = '先に仕事を計算してください。'; return; }
  const csv = WheelWorkAnalyzer.csv(wheelWorkReport[kind], wheelWorkReport);
  saveBlob(new Blob(['\ufeff', csv], {type:'text/csv;charset=utf-8'}),
    completedName.replace(/\.rwlog$/, `_wheel_work_${kind}.csv`));
}
let offlineMode = false, offlineUntil = 0;
let periodicSession = false;
let offlineGeneration = 0;
const offlineKey = 'freefoot-offline-run-until';
const targetChoices = [8, 10, 12];
let targetInitialized = false, targetBootId = null, requestedTargetDeg = null;
let angleInitialized = false, angleBootId = null, requestedInputPercent = null;
let currentInitialized = false, currentBootId = null, requestedInputCurrentMa = null;
let brakeInitialized = false, brakeBootId = null, requestedBrakeMaxMs = null;
const brakeChoices = [0, 20, 50];
const negativeWidthChoices = [0, 15, 20, 25, 30, 40, 50];
let adaptationInitialized = false, adaptationBootId = null, requestedAdaptation = null;
let modelInitialized = false, modelBootId = null, requestedEnergyModel = null;
const validInputCurrent = value => Number.isInteger(value) && value >= 100 && value <= 1200 && value % 10 === 0;
const validInputPercent = value => value === 0;
const nap = ms => new Promise(resolve => setTimeout(resolve, ms));
function crc32(data, crc = 0) {
  crc = ~crc;
  for (const b of data) {
    crc ^= b;
    for (let bit = 0; bit < 8; ++bit) crc = (crc >>> 1) ^ (0xedb88320 & -(crc & 1));
  }
  return (~crc) >>> 0;
}
async function request(path, {method = 'GET', kind = 'json', timeout = 3000, signal = null, readBody = null} = {}) {
  const controller = new AbortController();
  let timeoutCode;
  const abortFromCaller = () => controller.abort();
  if (signal?.aborted) abortFromCaller();
  else signal?.addEventListener('abort', abortFromCaller, {once:true});
  let timer;
  function waitingForNetwork(waiting, packetBudget = Infinity) {
    clearTimeout(timer);
    if (waiting) timer = setTimeout(() => {
      timeoutCode = packetBudget <= timeout ? 'packet_timeout' : 'request_timeout';
      controller.abort();
    }, Math.min(timeout, Math.max(0, packetBudget)));
  }
  waitingForNetwork(true);
  try {
    const response = await fetch(path, {method, signal: controller.signal, cache: 'no-store'});
    if (!response.ok) {
      const body = await response.text();
      const error = new Error(`${response.status}: ${body}`);
      error.status = response.status; error.responseText = body; throw error;
    }
    // Abort remains armed through body consumption, including response.json().
    if (readBody) return await readBody(response, waitingForNetwork);
    if (kind === 'bytes') return new Uint8Array(await response.arrayBuffer());
    if (kind === 'text') return await response.text();
    return await response.json();
  } catch (error) {
    if (readBody) controller.abort();
    if (timeoutCode) {
      const packetTimeout = timeoutCode === 'packet_timeout';
      const failure = new Error(packetTimeout ? 'ログのパケットを8秒以内に受信完了できませんでした。' :
        `通信の応答待ちが${timeout / 1000}秒を超えました（${path.split('?')[0]}）。`);
      failure.name = 'RequestTimeoutError'; failure.code = timeoutCode;
      failure.path = path.split('?')[0]; failure.timeout_ms = packetTimeout ? exportPolicy.packetWaitMs : timeout;
      throw failure;
    }
    throw error;
  } finally {
    clearTimeout(timer); signal?.removeEventListener('abort', abortFromCaller);
  }
}
function walkingEnergyTrial(s = latest) {
  return walkingTransferTrial(s) || /^walking-return-energy-v17(?:-|$)/.test(s?.diagnostic_build_id || '');
}
function walkingTransferTrial(s = latest) {
  return walkingAdmissionTrial(s) || /^walking-energy-transfer-v18(?:-|$)/.test(s?.diagnostic_build_id || '');
}
function walkingAdmissionTrial(s = latest) {
  return walkingFootFastTrial(s) || /^walking-energy-admission-v19(?:-|$)/.test(s?.diagnostic_build_id || '');
}
function walkingFootFastTrial(s = latest) {
  const id = s?.diagnostic_build_id || '';
  return /^walking-foot-fast-v20(?:-|$)/.test(id) || id === 'walking-foot-periodic40-v38' || supportTransferTrial(s);
}
function supportTransferTrial(s) {
  return /^walking-support-transfer-v39(?:-|$)/.test(s?.diagnostic_build_id || '');
}
function footTargetWalking(s = latest) {
  return stepEnergyWalking(s) || /^walking-support-transfer-v39-walk8-(?:foot1|yaw1(?:-align1)?|phase[1-6])-start1$/.test(s?.diagnostic_build_id || '');
}
function stepEnergyWalking(s = latest) {
  return /^walking-support-transfer-v39-walk8-(?:step[1-6]-start1|step6-(?:timing[12]|footcal1|course1|mount45c|grid45[a-m])|step7-(?:black|gyro)45a|step8-(?:cadence45[abcd]|gyro45a))$/.test(s?.diagnostic_build_id || '');
}
function stepEnergyProfile(s) {
  if (/step8-cadence45[abcd]$/.test(s?.diagnostic_build_id)) return 'step_energy_grid_v3';
  if (/step8-gyro45a$/.test(s?.diagnostic_build_id)) return 'step_energy_rocker_work_v7';
  if (/step7-black45a$/.test(s?.diagnostic_build_id)) return 'step_energy_grid_v2';
  if (/step7-gyro45a$/.test(s?.diagnostic_build_id)) return 'step_energy_rocker_work_v6';
  if (/step6-grid45[a-m]$/.test(s?.diagnostic_build_id)) return 'step_energy_grid_v1';
  if (s?.walking_profile) return s.walking_profile;
  if (/step6-(start1|timing[12]|footcal1|course1|mount45c)$/.test(s?.diagnostic_build_id)) return 'step_energy_rocker_work_v5';
  if (s?.diagnostic_build_id?.endsWith('step5-start1')) return 'step_energy_support_work_v4';
  if (s?.diagnostic_build_id?.endsWith('step4-start1')) return 'step_energy_whole_body_v3';
  return s?.diagnostic_build_id?.endsWith('step3-start1') ? 'step_energy_transfer_v2' : 'step_energy_frozen_v1';
}
function fixedSmallSway(s = latest) {
  return /step8-cadence45[cd]$/.test(s?.diagnostic_build_id || '');
}
function stepGoalText(s = latest) {
  if (fixedSmallSway(s)) return '遊脚の振り出し基準1.25 mm（足角から換算）';
  const profile = stepEnergyProfile(s);
  if (profile === 'step_energy_grid_v3' || profile === 'step_energy_rocker_work_v7')
    return '遊脚の振り出し基準を0から2.5 mmまで徐々に変更（足角から換算）';
  return profile === 'step_energy_frozen_v1' || profile === 'step_energy_transfer_v2'
    ? '足の前後差の目標8 mm'
    : '遊脚の振り出し基準3.9 mm（足角から換算）';
}
function pitchWalking(s = latest) {
  return s?.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase6-start1';
}
function selectableStartDirection(s = latest) {
  return footTargetWalking(s) || s?.diagnostic_build_id === 'walking-support-transfer-v39-walk8-energy9-start1';
}
function walkingRelease(s) {
  if (selectableStartDirection(s)) return 8;
  if (/^walking-support-transfer-v39-walk8-energy[1-9]$/.test(s?.diagnostic_build_id || '')) return 8;
  const match = /^walking-support-transfer-v39-walk([1-7])(?:-logfix[1-9][0-9]*)?$/.exec(s?.diagnostic_build_id || '');
  return match ? Number(match[1]) : 0;
}
function singleWalkingBuild(s = latest) {
  return walkingRelease(s) > 0;
}
function foreAftStopText(reason) {
  return ({
    fore_aft_outward_divergence:'前後の傾きが外向きに持続して増えたため、入力を停止しました。',
    fore_aft_invalid_sample:'前後の姿勢監視に必要なIMUデータが無効なため、入力を停止しました。',
    fore_aft_stale_sample:'前後の姿勢監視に必要なIMUの更新が古くなったため、入力を停止しました。',
    fore_aft_unobservable:'前後の姿勢を確認できないため、入力を見合わせています。',
    fore_aft_outward_candidate:'前後の外向きの動きを確認しているため、入力を見合わせています。'
  })[reason] || '';
}
function footStartBlockReason(s) {
  if (s.foot?.control_extension_deg && ['left_out_of_range','right_out_of_range'].includes(s.foot_control_reason)) {
    const side=s.foot_control_reason.startsWith('left')?'左足':'右足';
    return side + 'の位置が、校正端からの許容' + s.foot.control_extension_deg + '°を超えています。';
  }
  const messages = {
    camera_unavailable:'カメラの準備ができていません。',
    zero_not_ready:'足は検出されていても、足角度のゼロ点が未確定です。機体と足を静止させてください。',
    frame_zero_not_ready:'ゼロ点確定後の新しい画像を待っています。',
    frame_invalid:'足の画像を正常に取得できていません。',
    frame_timestamp_invalid:'画像時刻が無効です。角度の表示だけでは開始できません。',
    left_not_detected:'左足の有効な検出を待っています。',
    right_not_detected:'右足の有効な検出を待っています。',
    left_out_of_range:'左足は検出されていますが、角度が校正範囲外です。',
    right_out_of_range:'右足は検出されていますが、角度が校正範囲外です。',
    frame_stale:'足の画像が古いため、200ms以内の新しい画像を待っています。',
    angle_nonfinite:'足の角度を有効な数値として取得できていません。'
  };
  if (messages[s.foot_control_reason]) return messages[s.foot_control_reason];
  const f = s.foot || {};
  if (f.zero_ready === false) return messages.zero_not_ready;
  if (f.frame_valid === false) return messages.frame_invalid;
  if (f.frame_timestamp_valid === false) return messages.frame_timestamp_invalid;
  if (f.left_valid === false) return messages.left_not_detected;
  if (f.right_valid === false) return messages.right_not_detected;
  if (f.left_in_range === false && f.left_control_range_ok !== true) return messages.left_out_of_range;
  if (f.right_in_range === false && f.right_control_range_ok !== true) return messages.right_out_of_range;
  return '足の検出以外に、ゼロ点・校正範囲・画像時刻・鮮度の開始条件を確認しています。';
}
function statusFresh() {
  return !offlineMode && !lastStatusFailure && latest && Date.now() - lastSeen < 3500;
}
function controls() {
  const fresh = statusFresh();
  const showStartPose = (singleWalkingBuild() || latest?.diagnostic_build_id === 'walking-support-transfer-v39-left-transfer-carry1') && !offlineMode && !latest.running &&
    latest.state === 'READY_TO_MEASURE' && latest.export_phase === 'empty';
  $('walking-start-pose').hidden = !showStartPose;
  const startAttitude = showStartPose && fresh && latest.controller_fresh && latest.imu_ok && latest.mekf;
  const pitch = startAttitude?.pitch_deg;
  $('walking-start-pitch').textContent = startAttitude?.valid && startAttitude.fresh && Number.isFinite(pitch)
    ? (pitch > 0 ? '+' : '') + format(pitch) + '°' : '更新待ち';
  const busy = commandInFlight || previewRunning || poseRunning || diagnosticInFlight || !!latest?.command?.pending;
  const building = latest?.export_phase === 'building';
  $('start').disabled = !fresh || busy || transferRunning || !latest.ready || !latest.upright_reference?.valid || latest.running || latest.export_phase !== 'empty';
  $('inverse-start').disabled = $('start').disabled;
  $('work-start').disabled = !fresh || busy || transferRunning || !latest.ready || latest.running || latest.export_phase !== 'empty' || !!latest.upright_reference?.capturing;
  $('work-start-10').disabled = $('work-start').disabled;
  $('work-start-12').disabled = $('work-start').disabled;
  if (latest?.foot_control_required && !latest.foot_control_ready) $('work-start').disabled = true;
  $('walking-start-direction').hidden = !selectableStartDirection();
  $('start-direction').disabled = $('walking-start-direction').hidden || $('work-start').disabled;
  if ($('walking-start-direction').hidden) $('start-direction').value = 'normal';
  const blocked = ((pitchWalking() || stepEnergyWalking()) ? '歩行' : '±8°') + 'を開始できません：';
  $('work-start-status').textContent = offlineMode ? '本体の測定状態を確認しています。' : !fresh ? blocked + '本体との通信を確認してください。' :
    latest.running ? blocked + '測定中です。' :
    busy || transferRunning ? blocked + '処理の完了を待っています。' :
    latest.export_phase !== 'empty' ? blocked + 'ログ保存後に「次の測定へ」進んでください。' :
    latest.upright_reference?.capturing ? blocked + '基準姿勢を取得中です。' :
    !latest.ready ? blocked + 'IMUとモータの準備を待っています。' :
    latest.foot_control_required && !latest.foot_control_ready ? blocked + footStartBlockReason(latest) :
    singleWalkingBuild() ? '歩行を開始できます。機体を床に置いて静止させてください。' :
    walkingFootFastTrial(latest) ? '±8°の開始条件を満たしました。最初はモータを開始せず、足角度と画像の更新を確認してください。' :
    '±8°を開始できます。機体と足を静止させてボタンを押してください。';
  $('probe-batch').disabled = $('start').disabled;
  $('probe-extended').disabled = $('start').disabled;
  $('probe-positive-current').disabled = $('start').disabled;
  $('upright-reference-capture').disabled = !fresh || busy || transferRunning || building ||
    !latest.controller_fresh || !latest.imu_ok || latest.running || latest.pulse_active || latest.motor_mA !== 0 ||
    !['READY_TO_MEASURE', 'FINISHED', 'ESTOP'].includes(latest.state);
  $('cg-save').disabled = $('upright-reference-capture').disabled;
  $('cg-capture').disabled = $('cg-save').disabled;
  $('cg-shift').disabled = $('cg-save').disabled;
  const dedicatedSelected = $('energy-model').value === 'bridge_inverse';
  $('target').disabled = $('start').disabled || dedicatedSelected;
  $('input-percent').disabled = $('start').disabled;
  $('input-current').disabled = $('start').disabled || dedicatedSelected;
  $('energy-model').disabled = $('start').disabled;
  $('brake-max').disabled = $('start').disabled || ['bridge','bridge_inverse'].includes($('energy-model').value);
  $('peak-adaptation').disabled = $('start').disabled || dedicatedSelected;
  $('clear').disabled = !fresh || busy || transferRunning || building || latest.export_priority_active ||
    latest.running || !['FINISHED', 'ESTOP'].includes(latest.state);
  $('download').disabled = busy || transferRunning || (fresh ? !latest.downloadable || latest.running : !resumableExport());
  $('cancel').disabled = !transferRunning;
  $('csv').disabled = !completedFoot;
  $('preview').disabled = !fresh || busy || transferRunning || building || latest.running || !latest.foot?.preview_available;
  $('preview-save').disabled = !previewEvidence || previewRunning;
  const poseReady = fresh && latest.controller_fresh && !busy && !transferRunning && !building && !latest.running &&
    latest.state === 'READY_TO_MEASURE' && latest.foot?.zero_ready && latest.foot?.preview_available && latest.mekf?.inputs?.valid;
  $('pose-base').disabled = !poseReady || !!poseSession;
  $('pose-add').disabled = !poseReady || !poseSession?.baseline || poseSession.poses.length >= PoseComparison.limits.max_poses;
  $('pose-cancel').disabled = !poseRunning;
  $('pose-save').disabled = !poseSession?.baseline || poseRunning;
  $('pose-reset').disabled = !poseSession || poseRunning || (!!poseSession.baseline && !poseSaved);
  if ($('usb-diag')) $('usb-diag').disabled = !fresh || commandInFlight || transferRunning;
  if ($('reconnect')) $('reconnect').style.display = offlineMode ? 'inline-block' : 'none';
}
function setOffline(waitMs) {
  ++offlineGeneration;
  offlineMode = true; offlineUntil = Date.now() + Math.max(0, Math.min(30000, waitMs));
  try { sessionStorage.setItem(offlineKey, String(offlineUntil)); } catch (_) {}
  renderOffline();
}
function clearOffline() {
  ++offlineGeneration;
  offlineMode = false; offlineUntil = 0;
  try { sessionStorage.removeItem(offlineKey); } catch (_) {}
}
function renderOffline() {
  renderGaitTurn(null);
  const walking = singleWalkingBuild() && requestedEnergyModel === 'work_control' && requestedTargetDeg === 8;
  const remaining = Math.max(0, Math.ceil((offlineUntil - Date.now()) / 1000));
  $('connection').textContent = remaining ? 'Web更新を休止中 · Wi-Fi接続を維持してください' : 'Webの復帰待ち · 自動再試行';
  $('state').textContent = 'Web休止中';
  $('run-target').textContent = requestedTargetDeg === null
    ? '目標角度はWeb復帰後に確認します。'
    : walking && stepEnergyWalking() ? 'ピッチ歩行 · ' + stepGoalText()
    : walking && pitchWalking() ? 'ピッチ歩行 · 胴体の目標振幅は最大5.5°'
    : walking ? `目標角度：±${requestedTargetDeg}°` : `目標角度：${requestedTargetDeg}°（ZEROクロスで入力時間を計算）`;
  $('run-percent').textContent = requestedInputPercent === null
    ? '通常入力はZEROクロスで行います。'
    : walking ? '開始要求：足角度と胴体の減速を使って補助入力を決めます。'
    : requestedEnergyModel === 'work_control' && requestedTargetDeg === 8 && walkingEnergyTrial()
      ? walkingTransferTrial() ? '開始要求：戻りを救済し、実ZEROクロスで主入力を再計算' : '開始要求：左右の不足エネルギーから入力時間を選択'
    : requestedEnergyModel === 'work_control'
      ? '開始要求：正側300・350・400 mAから選択、負側300 mA'
      : `開始要求：ZEROクロスで${requestedInputCurrentMa} mA、入力時間はエネルギーから計算`;
  $('run-brake').textContent = requestedBrakeMaxMs === null
    ? '負側ブレーキ上限はWeb復帰後に確認します。'
    : walking ? '開始要求：不足する仕事に応じて補助の通電幅を選びます。'
    : requestedEnergyModel === 'work_control' && requestedTargetDeg === 8 && walkingEnergyTrial()
      ? walkingTransferTrial() ? '開始要求：救済と主入力を合わせて半周期80ms以内の試験範囲' : '開始要求：主入力・救済とも最大80msの試験範囲'
    : requestedEnergyModel === 'work_control' ? '開始要求：負側はエネルギー差から選択。上限は25 msから段階的に調整'
    : requestedEnergyModel === 'bridge_probe_positive_current' ? '開始要求：負側40 ms固定、正側300・350・400 mAを順序を変えて測定'
    : requestedEnergyModel === 'bridge_probe_extended' ? '開始要求：負側30・35・40 msを順序を変えて測定'
    : requestedEnergyModel === 'bridge_probe_batch' ? '開始要求：負側5条件を順序を変えて測定'
      : requestedEnergyModel === 'bridge_inverse' ? '開始要求：次ピークのエネルギーから負側入力を選択'
      : `開始要求：負側ブレーキ上限 ${requestedBrakeMaxMs} ms`;
  $('run-model').textContent = requestedEnergyModel === 'bridge'
    ? '開始要求：旧到達角予測をエネルギーに換算（逆入力なし）'
    : walking && walkingRelease(latest) === 8 ? '開始要求：左右とも次の支持までに不足する仕事を見積もります。'
    : walking ? '開始要求：左支持に移った後も揺れが続くよう、補助する仕事を見積もります。'
    : requestedEnergyModel === 'work_control' && requestedTargetDeg === 8 && walkingTransferTrial()
      ? walkingAdmissionTrial() ? '開始要求：前倒し候補のモデル支持を確認し、範囲外はZEROで再評価。前後の持続逸脱では入力停止'
        : '開始要求：救済は戻りの不足分、主入力は次ピークの不足分から選択'
    : requestedEnergyModel === 'work_control' ? '開始要求：ホイールの仕事から次ピークの位置エネルギーを予測して入力を選択'
    : requestedEnergyModel === 'bridge_probe_positive_current' ? '開始要求：固定脚・正側電流3条件の一括実験'
    : requestedEnergyModel === 'bridge_probe_extended' ? '開始要求：固定脚・負側3条件の一括実験'
    : requestedEnergyModel === 'bridge_probe_batch' ? '開始要求：固定脚・負側5条件の一括実験'
    : requestedEnergyModel === 'bridge_inverse' ? '開始要求：次ピークの位置エネルギーから負側入力を選択'
    : requestedEnergyModel === 'quadratic' ? '開始要求：二次エネルギー式' : '予測式はWeb復帰後に確認します。';
  $('remaining').textContent = remaining ? `${remaining} s（Web復帰目安）` : '復帰待ち';
  $('run-adaptation').textContent = requestedAdaptation === null
    ? '学習補正の設定はWeb復帰後に確認します。'
    : `開始要求：予測誤差の学習補正 ${requestedAdaptation ? '使用する' : '使用しない'}`;
  if (walking && stepEnergyWalking()) renderWalkingProfile(stepEnergyProfile(latest));
  for (const id of ['pitch', 'current', 'right', 'left', 'fps']) $(id).textContent = '—';
  $('guide').textContent = `本体で制御・観測・記録を行います。開始5秒＋測定${['work_control','bridge_probe_batch','bridge_probe_extended','bridge_probe_positive_current'].includes(requestedEnergyModel) ? 30 : 15}秒＋終了5秒が予定時間です。前後90°以上の傾斜でSTOPします。横倒しは姿勢STOPの対象にしません。表示時間はPC側の目安で、実際の進行・終了を確認した値ではありません。` +
    (walkingAdmissionTrial() ? ' 前後の持続逸脱でも入力を停止します。' : '');
  $('foot-status').textContent = '足角度の画面更新を停止。本体内の記録は継続します。';
  $('mekf-axes').textContent = '運転中の姿勢表示を停止しています。';
  controls();
}

function periodicFootText(p) {
  const side = s => Number.isFinite(s?.estimated_deg)
    ? `${format(s.estimated_deg)}°（観測から${Math.round(s.age_us / 1000)} ms）` : '推定無効';
  if (!p.count || p.packet_age_ms > 150) return '足角度の定周期更新待ち';
  return `足角度　左 ${side(p.left)}　右 ${side(p.right)} · 平均${format(p.published_hz,1)} Hz · 更新${p.count}回（両足有効${p.both_valid}回）· 周期抜け${p.missed}回`;
}
function renderGaitTurn(turn) {
  const line = $('gait-turn');
  line.hidden = !turn;
  line.textContent = '';
  if (!turn) return;
  if (!turn.end_ms) {
    line.textContent = '旋回の観測　左右一往復の完了待ち';
    return;
  }
  const time = ms => format(ms / 1000, 2) + '秒';
  const side = n => n === 1 ? '右足' : '左足';
  const confirmedNow = turn.confirmed_ms === turn.end_ms && Math.abs(turn.confirmed_side) === 1;
  let summary;
  if (confirmedNow) summary = side(turn.confirmed_side) + 'の前振れが小さく、旋回を確認';
  else if (turn.reason === 'pending' && Math.abs(turn.weak_side) === 1)
    summary = side(turn.weak_side) + 'の前振れ小・次の周期と照合';
  else if (turn.reason === 'gyro_unavailable') summary = '相対方位を取得できず';
  else if (turn.reason === 'coverage' || turn.reason === 'phase') summary = '一往復分の有効な観測が不足';
  else summary = '継続した旋回は未確認';
  const measurements = Number.isFinite(turn.left_deg) && Number.isFinite(turn.right_deg)
    ? `　前振れ 左${format(turn.left_deg, 1)}°／右${format(turn.right_deg, 1)}°` : '';
  const tempo = Number.isFinite(turn.start_ms) && turn.start_ms > 0 &&
    turn.start_ms < turn.mid_ms && turn.mid_ms < turn.end_ms && turn.reason !== 'phase'
    ? `　揺動テンポ ${format(2000 / (turn.end_ms - turn.start_ms), 2)} 半周期/秒` : '';
  const heading = Number.isFinite(turn.pair_yaw_delta_deg)
    ? `　2周期の相対方位変化 ${format(turn.pair_yaw_delta_deg, 1)}°`
    : Number.isFinite(turn.yaw_delta_deg) ? `　1周期の相対方位変化 ${format(turn.yaw_delta_deg, 1)}°` : '';
  const previous = !confirmedNow && turn.confirmed_ms > 0 && Math.abs(turn.confirmed_side) === 1
    ? `　前回の旋回確認 ${time(turn.confirmed_ms)}（${side(turn.confirmed_side)}の前振れ小）` : '';
  line.textContent = `測定${time(turn.end_ms)}の周期　${summary}${measurements}${tempo}${heading}${previous}`;
}
const format = (n, digits = 2) => Number.isFinite(n) ? n.toFixed(digits) : '—';
function drawMarkers(f) {
  const ctx = $('markers').getContext('2d'); ctx.clearRect(0, 0, 640, 120);
  for (const [name, x, y, range] of [['A / 右', f.right_x, 35, f.range?.right_support_x ?? [42, 173]],
      ['B / 左', f.left_x, 90, f.range?.left_support_x ?? [43.5, 177.5]]]) {
    const [lo, hi] = range;
    ctx.fillStyle = '#dce8e5'; ctx.fillRect(lo * 2, y - 13, (hi - lo) * 2, 26);
    ctx.strokeStyle = '#aab8c6'; ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(640, y); ctx.stroke();
    ctx.fillStyle = '#304962'; ctx.font = '12px system-ui'; ctx.fillText(name, 5, y - 16);
    if (Number.isFinite(x)) { ctx.fillStyle = '#145fad'; ctx.beginPath(); ctx.arc(x * 2, y, 7, 0, 2 * Math.PI); ctx.fill(); }
  }
}
function footIssues(f, stale, terminal) {
  const issues = [];
  if (terminal) issues.push('測定終了後はカメラ停止中。足角度は最終フレームの値です。');
  else if (stale) issues.push('画像更新なし');
  if (f.frame_valid === false) issues.push('画像取得失敗');
  else if (f.frame_timestamp_valid === false) issues.push('画像時刻が無効');
  const reasons = {low_contrast: '未検出（明暗差不足）', low_weight: '未検出（白領域不足）',
    bad_shape: '白領域の幅が不適合', ambiguous: '候補を区別できません',
    track_jump: '検出位置が急変', reacquiring: '再捕捉中'};
  for (const [side, label] of [['right', '右'], ['left', '左']]) {
    if (f[side + '_valid']) {
      if (f[side + '_in_range'] === false) {
        if (f[side + '_control_range_ok'] === true)
          issues.push(label + '：許容範囲内（校正端から' + format(f[side + '_extrapolation_deg'],1) + '°の外挿）');
        else issues.push(label + (f.control_extension_deg ? '：許容' + f.control_extension_deg + '°を超える範囲外' : '：設定範囲外'));
      }
    } else {
      const reason = f[side + '_reason'];
      if (reasons[reason]) issues.push(label + '：' + reasons[reason]);
      else if (reason === 'no_frame' && f.frame_valid !== false) issues.push(label + '：画像なし');
      else if (!reason) issues.push(label + '：未検出または未校正'); // Older status data.
    }
  }
  if (f.overflow) issues.push('記録容量超過');
  return issues.length ? ' · ' + issues.join(' · ') : '';
}
function footFastTiming(f, stale, terminal) {
  const ms = (value, divisor=1) => Number.isFinite(value) && value >= 0 ? format(value/divisor,1) : '—';
  return ` · ${terminal ? '最終更新' : '更新'} ${format(stale && !terminal ? 0 : f.fps,1)} fps（目標 ${format(f.target_fps ?? 15,0)}）` +
    ` · 認識 ${ms(f.recognition_us,1000)} ms（最大 ${ms(f.recognition_max_us,1000)}）` +
    ` · driverフレーム→ready ${ms(f.frame_to_ready_ms)} ms`;
}
function render(s) {
  renderGaitTurn(s.gait_turn);
  if (singleWalkingBuild(s)) {
    $('work-title').textContent = '歩行のエネルギー制御';
    $('work-description').textContent = fixedSmallSway(s)
      ? '両足をそろえ、白い紙の幅4 mmの黒帯を両足の中央に通してください。胴体の揺れは1.7°相当のエネルギーを目標に保ちます。黒帯が見えない間はジャイロで向きを補正します。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_grid_v3'
      ? '両足をそろえ、白い紙の幅4 mmの黒帯を両足の中央に通してください。胴体の揺れを1.7°相当から始め、約2.4秒かけて歩行に移ります。黒帯を見失うとジャイロで向きを補正します。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_rocker_work_v7'
      ? '両足をそろえて、胴体の揺れを1.7°相当から始めます。進路はジャイロで補正します。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_grid_v2'
      ? '白い紙の幅4 mmの黒帯を両足の中央に通し、帯に沿って置いてください。中央へ戻るときに不足する仕事を補い、撮影時の姿勢から黒帯の向きと位置を求めて進路を補正します。見失った間はジャイロを使います。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_grid_v1'
      ? /grid45m$/.test(s.diagnostic_build_id)
        ? '黒帯追従試験。白い紙の幅4 mmの黒帯を両足の中央に通し、帯に沿って置いてください。見失った間はジャイロで歩行を続けます。'
        : '方眼追従試験。白い実線を両足の中央に合わせ、線に沿って置いてください。線を見失ってもジャイロで歩行を続けます。' +
        (/grid45[kl]$/.test(s.diagnostic_build_id) ? '足角度を優先し、線の位置が不明なときは向きだけを使います。' :
         /grid45j$/.test(s.diagnostic_build_id) ? '歩行はgrid45iと同じ制御です。新しい方眼補正は比較用に記録するだけです。' : '')
      : stepEnergyWalking(s) && ['step_energy_rocker_work_v5','step_energy_rocker_work_v6'].includes(stepEnergyProfile(s))
      ? '左右5°の機械ストッパーで両足をそろえて開始します。足の振り出しに必要な仕事を調節し、胴体の揺れが速すぎるときは制動します。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_support_work_v4'
      ? '足を前後にそろえて開始します。前振れは機械ストッパーで制限します。胴体の揺れと両足の動きで、次の支持足へ体重を移す仕事を調節します。'
      : stepEnergyWalking(s) && stepEnergyProfile(s) === 'step_energy_whole_body_v3'
      ? '左右の足を前後にそろえて開始してください。30秒間、腰の推定前進速度、胴体の傾き、左右の足の前振れを使って、次の足へ体重を移す仕事を調節します。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-step3-start1'
      ? '左右の足を前後にそろえてから開始してください。30秒間、左右の足の前振れと胴体の戻りを観測して歩調を上げます。各側の前後差の目標は8 mmです。'
      : stepEnergyWalking(s)
      ? '左右の足を前後にそろえてから開始してください。足角から求める前後差の目標は各側8 mm、胴体のエネルギー基準は7.3°です。30秒間、揺れと足の出方、旋回に応じてホイールの電流を更新します。'
      : pitchWalking(s)
      ? '小歩幅のピッチ歩行を30秒測定します。開始前に左右の足を前後にそろえてください。胴体の目標振幅は5.5°を上限とし、機体の揺れに合わせて通電します。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase5-start1'
      ? '始動前に足を前後にそろえてください。左右の足の振れ幅を目標にし、両足の動きを観測できた周期から胴体の傾きと必要なホイール仕事を決めます。測定は30秒です。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase4-start1'
      ? '開始前に左右の足を前後にそろえてください。左足を振るための傾きが不足し、足角差から減速の増加を予測したときは、胴体が中央に戻る途中で仕事を加えます。左右の揺れの目標は±8°、測定は30秒です。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase3-start1'
      ? '開始前に左右の足を前後にそろえてください。左足の振り出し不足が続くと、胴体の揺れに余裕がある側の通電を調整します。左右の揺れの目標は±8°、測定は30秒です。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase2-start1'
      ? '開始前に左右の足を前後にそろえてください。左足が十分に振れないときは、前回の胴体の揺れとホイールの仕事から次の振幅を予測して通電します。左右の揺れの目標は±8°、測定は30秒です。'
      : s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-phase1-start1'
      ? '開始前に左右の足を前後にそろえてください。左足の振り出しに必要な仕事から通電幅を決め、胴体が中央に再接近したときは必要に応じて戻りを補助します。左右の揺れの目標は±8°、測定は30秒です。'
      : footTargetWalking(s)
      ? '胴体が中央へ戻るときに振り出した足に残る前振れ角を予測し、左右それぞれの目標に合わせてホイールの仕事を調整します。胴体の左右角の目標は±8°、測定は30秒です。'
      : walkingRelease(s) === 8
      ? '左右それぞれで足角度と胴体の減速から次の支持までに必要な仕事を見積もります。測定は30秒です。片側に傾いて静止すると、自動で揺り戻す場合があります。'
      : walkingRelease(s) >= 6
      ? '足角度と胴体の減速から左足に支持が移るための入力を選びます。30秒の測定中、片側に傾いて静止すると、自動で揺り戻す場合があります。'
      : '足角度と胴体の減速を使い、左足に支持が移った後に必要な仕事を見積もって、戻りを補助します。';
    if (/^walking-support-transfer-v39-walk8-yaw1(?:-align1)?-start1$/.test(s.diagnostic_build_id))
      $('work-description').textContent += ' ジャイロで一往復ごとの旋回を測り、直進に向けて左右の仕事配分を調整します。';
    if (s.diagnostic_build_id === 'walking-support-transfer-v39-walk8-yaw1-align1-start1')
      $('work-description').textContent += ' 測定開始時は左右の足を前後にそろえて静止させてください。そのときの左右差を基準に、この走行でどちらの足がより前に出たかを比較します。';
  } else if (walkingAdmissionTrial(s)) {
    const fast = walkingFootFastTrial(s);
    $('work-title').textContent = s.foot_periodic ? '歩行のエネルギー制御（v38・足角度40 Hz・30秒）' : fast ? '歩行のエネルギー制御（v20・足角度低遅延版・30秒）' : '歩行のエネルギー制御（v19・30秒）';
    const predictTransfer = supportTransferTrial(s);
    if (predictTransfer) $('work-title').textContent = '歩行のエネルギー制御（v39・荷重移行予測の記録・30秒）';
    $('work-description').textContent = (s.foot_periodic ? '測定中も足角度と更新回数を約2秒ごとに表示します。' : fast ? '今回のv20は足角度低遅延版です。±8°の制御方式はv19を継承します。' : '今回のv19は±8°を使用します。') +
      '戻りの救済後、実ZEROクロスで主入力を再計算します。救済と主入力を合わせて半周期80ms以内の試験範囲です。前倒し候補のモデル支持を確認し、範囲外はZEROで再評価します。前後の持続逸脱では入力を停止します。開始できない理由は±8°ボタンの下に表示します。±10°・±12°は別の比較方式です。' +
      (s.foot?.control_extension_deg ? ' 校正端から' + s.foot.control_extension_deg + '°以内のずれは許容し、外挿として記録します。' : '') +
      (fast ? ' 最初はモータを開始せず、足角度と画像の更新を確認してください。画像更新は目標' + format(s.foot?.target_fps ?? 15,0) + 'fpsで、実際の更新速度と遅延は下に表示します。時刻差はdriver基準で、露光時刻との対応は未校正です。' : '');
    const turnVersion = /^walking-support-transfer-v39-(turn[123])$/.exec(s.diagnostic_build_id);
    if (turnVersion) {
      $('work-title').textContent = '歩行のエネルギー制御（' + turnVersion[1] + '・左右の足運びと旋回・30秒）';
      $('work-description').textContent += ' ±8°歩行では、一往復ごとに足の前振れと相対方位を測ります。右足の前振れ不足と負方向の旋回が続くと、実測で右足が振り出される半周期には通常入力の仕事を加え、左足が振り出される半周期には十分な揺れがあるときに仕事を減らします。補正前後の幅はRWLOGに記録します。';
    } else if (s.diagnostic_build_id === 'walking-support-transfer-v39-carry2') {
      $('work-title').textContent = '歩行のエネルギー制御（carry2・足裏円弧までの戻り補助・30秒）';
      $('work-description').textContent += ' ±8°で戻りの救済が必要なとき、受け足の円弧まで進む仕事を見積もります。主入力用の時間を考慮して救済幅を決め、RWLOGに記録します。';
    } else if (predictTransfer) {
      $('work-description').textContent += ' ±8°では荷重移行を予測し、惰性と通電の開始・幅を比較してRWLOGに記録します。実際の電流指令はv19が決めます。';
    }
  } else if (walkingTransferTrial(s)) {
    $('work-title').textContent = '歩行のエネルギー制御（v18・30秒）';
    $('work-description').textContent = '今回のv18は±8°を使用します。戻りの不足分を救済した後、実ZEROクロスで主入力を再計算します。救済と主入力を合わせて半周期80ms以内の試験範囲です。足の認識が一時的に欠けたときは、新しい画像と機体の減速条件を確認して救済します。開始できない理由は±8°ボタンの下に表示します。±10°・±12°は別の比較方式です。' +
      (s.foot?.control_extension_deg ? ' 校正端から' + s.foot.control_extension_deg + '°以内のずれは許容し、外挿として記録します。' : '');
  } else if (walkingEnergyTrial(s)) {
    $('work-title').textContent = '歩行のエネルギー制御（v17・30秒）';
    $('work-description').textContent = '今回のv17は±8°を使用します。左右の到達エネルギーの予測誤差と、足が前に出た状態の戻り不足を考慮して入力時間を選びます。主入力・救済は最大80msの試験範囲です。開始できない理由は±8°ボタンの下に表示します。±10°・±12°は別の比較方式です。' +
      (s.foot?.control_extension_deg ? ' 校正端から' + s.foot.control_extension_deg + '°以内のずれは許容し、外挿として記録します。' : '');
  }
  $('connection').textContent = s.controller_fresh ? '接続中' : '接続中 · 制御状態の更新が停止';
  $('firmware-revision').textContent = `本体プログラム：${s.revision || '不明'}`;
  if (s.diagnostic_build_id) $('firmware-revision').textContent += ` (${s.diagnostic_build_id})`;
  $('state').textContent = s.state; $('remaining').textContent = format(s.remaining_ms / 1000, 1) + ' s';
  $('pitch').textContent = format(s.pitch_deg) + '°';
  $('current').textContent = `${s.motor_mA} / ${s.actual_mA} mA`;
  const f = s.foot, stale = !Number.isFinite(f.age_ms) || f.age_ms < 0 || f.age_ms > 500;
  const terminal = ['FINISHED', 'ESTOP'].includes(s.state);
  if (targetChoices.includes(s.target_deg)) {
    if (!targetInitialized || targetBootId !== s.boot_id || s.running || terminal) {
      $('target').value = String(s.target_deg);
      targetInitialized = true; targetBootId = s.boot_id;
    }
  }
  if (validInputPercent(s.input_peak_percent) &&
      (!angleInitialized || angleBootId !== s.boot_id || s.running || terminal)) {
    $('input-percent').value = String(s.input_peak_percent);
    angleInitialized = true; angleBootId = s.boot_id;
  }
  if (validInputCurrent(s.input_current_mA) &&
      (!currentInitialized || currentBootId !== s.boot_id || s.running || terminal)) {
    $('input-current').value = String(s.input_current_mA);
    currentInitialized = true; currentBootId = s.boot_id;
  }
  if (brakeChoices.includes(s.brake_max_ms) &&
      (!brakeInitialized || brakeBootId !== s.boot_id || s.running || terminal)) {
    $('brake-max').value = String(s.brake_max_ms);
    brakeInitialized = true; brakeBootId = s.boot_id;
  }
  if (['bridge','bridge_inverse','work_control','bridge_probe','bridge_probe_batch','bridge_probe_extended','bridge_probe_positive_current','quadratic'].includes(s.energy_model) &&
      (!modelInitialized || modelBootId !== s.boot_id || s.running || terminal)) {
    $('energy-model').value = s.energy_model === 'work_control' || s.energy_model.startsWith('bridge_probe') ? 'bridge' : s.energy_model;
    modelInitialized = true; modelBootId = s.boot_id;
  }
  if (!adaptationInitialized || adaptationBootId !== s.boot_id || s.running || terminal) {
    $('peak-adaptation').value = s.peak_adaptation_enabled ? '1' : '0';
    adaptationInitialized = true; adaptationBootId = s.boot_id;
  }
  $('run-adaptation').textContent = (s.running || terminal) && walkingTransferTrial(s) && s.target_deg === 8 && s.energy_model === 'work_control'
    ? '到達予測の補正：救済のない周期だけで更新'
    : s.running || terminal
    ? `今回の予測誤差の学習補正：${s.peak_adaptation_enabled ? '使用する' : '使用しない'}`
    : '学習補正の設定は測定開始時に確定します。';
  $('run-percent').textContent = (s.running || terminal) && walkingEnergyTrial(s) && s.target_deg === 8 && s.energy_model === 'work_control'
    ? walkingTransferTrial(s) ? '今回の入力：戻りを救済し、実ZEROクロスで主入力を再計算' : '今回の入力：左右の不足エネルギーから入力時間を選択'
    : s.running || terminal
    ? s.energy_model === 'work_control'
      ? '今回の入力：正側300・350・400 mAから選択、負側300 mA'
      : s.energy_model === 'bridge_probe_positive_current'
      ? '今回の入力：正側300・350・400 mA、負側300 mA。正側の入力時間は従来の計算で可変'
      : `今回の入力：ZEROクロスで${s.input_current_mA} mA、入力時間は可変`
    : '通常入力はZEROクロスで行います。';
  $('run-target').textContent = s.running || terminal
    ? pitchWalking(s) && s.energy_model === 'work_control' && s.target_deg === 8
      ? 'ピッチ歩行 · 胴体の目標振幅は最大5.5°' : `今回の目標角度：${format(s.target_deg, 0)}°`
    : '目標角度は測定開始時に確定します。';
  $('run-brake').textContent = (s.running || terminal) && walkingEnergyTrial(s) && s.target_deg === 8 && s.energy_model === 'work_control'
    ? walkingTransferTrial(s) ? '今回の入力時間：救済と主入力を合わせて半周期80ms以内。保護後の残不足も記録します。' : '今回の入力時間：主入力・救済とも最大80ms。保護後の残不足も記録します。'
    : s.running || terminal
    ? s.energy_model === 'bridge_probe_positive_current' ? '今回の負側入力：300 mA・40 msに固定'
      : s.energy_model === 'bridge_probe_extended' ? '今回の負側入力：30・35・40 msを3条件ずつ順序を変更'
      : s.energy_model === 'bridge_probe_batch' ? '今回の負側入力：0・10・15・20・25 msを5条件ずつ順序を変更'
      : s.energy_model === 'work_control' ? (s.target_deg>8 ? '今回の負側入力：エネルギー差から無入力・ブレーキ・不足時の補助入力を選択。補助入力は実測結果に応じて25 msから段階的に拡張' : `今回の負側入力：エネルギー差から0または10～70 msを選択。40 ms超は正側${format(s.target_deg-.2,1)}°以上で段階的に許可`)
      : s.energy_model === 'bridge_inverse' ? '今回の負側入力：実測0〜25 ms、ピークを確認して最大30 ms'
      : s.energy_model === 'bridge' ? '今回の旧式換算：ブレーキなし' : `今回の負側ブレーキ上限：${s.brake_max_ms} ms`
    : '負側ブレーキ上限は測定開始時に確定します。';
  $('run-model').textContent = (s.running || terminal) && walkingTransferTrial(s) && s.target_deg === 8 && s.energy_model === 'work_control'
    ? walkingAdmissionTrial(s) ? '今回の候補：前倒し候補のモデル支持を確認し、範囲外はZEROで再評価'
      : '今回の予測：救済は戻り通過の不足分、主入力は次ピークの不足分から選択'
    : s.running || terminal
    ? s.energy_model === 'bridge_probe_positive_current' ? '今回の方式：正側電流300・350・400 mAを順序変更、負側40 ms固定'
      : s.energy_model === 'bridge_probe_extended' ? '今回の方式：正側は従来制御、負側は30・35・40 msの一括実験'
      : s.energy_model === 'bridge_probe_batch' ? '今回の方式：正側は従来制御、負側は5条件の一括実験'
      : s.energy_model === 'work_control' ? '今回の予測式：ホイールの入力後の仕事を含めて次ピークを予測'
      : s.energy_model === 'bridge_inverse' ? '今回の予測式：次ピークの位置エネルギーから負側入力時間を選択'
      : s.energy_model === 'bridge' ? '今回の予測式：旧到達角予測をエネルギーに換算' : '今回の予測式：二次エネルギー式'
    : '予測式は測定開始時に確定します。';
  renderWalkingProfile(stepEnergyWalking(s) ? stepEnergyProfile(s) : s.walking_profile);
  $('right').textContent = f.right_valid && (!stale || terminal) ? format(f.right_deg) + '°' : '—';
  $('left').textContent = f.left_valid && (!stale || terminal) ? format(f.left_deg) + '°' : '—';
  $('fps').textContent = terminal ? '停止中' : `${format(stale ? 0 : f.fps, 1)} / ${format(f.target_fps ?? 15,0)} fps`;
  const footUse = pitchWalking(s) || stepEnergyWalking(s) ? 'ピッチ歩行の制御に使用' : '8°試験の制御に使用';
  $('foot-status').textContent = `足角度（${s.foot_control_required ? footUse : '任意'}） · ${f.zero_ready ? 'ゼロ点確定' : 'ゼロ点未確定（' + (f.zero_samples ?? 0) + '枚）'} · 記録${f.frames ?? 0}枚 · 画像取得失敗${f.failures ?? 0}回` +
    footIssues(f, stale, terminal) + (walkingFootFastTrial(s) ? footFastTiming(f, stale, terminal) : '');
  if (s.foot_periodic) $('foot-status').textContent += ' · ' + periodicFootText(s.foot_periodic);
  if (!terminal && !stale && 'black_band_width_px' in f) {
    $('foot-status').textContent += f.grid_age_ms == null || f.grid_age_ms > 250
      ? ' · 黒帯の画像待ち' : f.black_band_width_px > 0
      ? ` · 黒帯検出（幅 ${format(f.black_band_width_px,1)} px）` : ' · 黒帯未検出';
  } else if (!terminal && !stale && 'grid_period_px' in f) {
    $('foot-status').textContent += f.grid_period_px > 0
      ? ` · 方眼検出（実線間隔 ${format(f.grid_period_px,1)} px）` : ' · 方眼未検出';
  }
  const reference = s.upright_reference;
  const cg = s.lateral_cg;
  $('cg-status').textContent = cg?.capturing ? '自然な静止姿勢を測定中です。機体を支えず、動かさないでください。' :
    cg?.automatic ? `自動補正 · 等価重心ずれ ${format(cg.shift_mm, 3)} mm · 観測${cg.pairs ?? 0}往復／更新${cg.updates ?? 0}回 · ＋${s.target_deg}° ${format(cg.positive_target_mj, 3)} mJ／−${s.target_deg}° ${format(cg.negative_target_mj, 3)} mJ` :
    cg?.valid ? `重心ずれ ${format(cg.shift_mm, 3)} mmを適用 · ＋${s.target_deg}°の目標 ${format(cg.positive_target_mj, 3)} mJ · −${s.target_deg}°の目標 ${format(cg.negative_target_mj, 3)} mJ` :
      '絶対角基準の補正は未設定です。仕事に基づく制御では補正ゼロから自動更新します。';
  $('upright-reference-status').textContent = reference.capturing
    ? '基準を取得中です。約2秒間、今の姿勢で静止させてください。'
    : reference.valid
      ? `比較用の姿勢を保存済み（更新${reference.revision}回） · 保存姿勢との差 ${format(reference.relative_pitch_deg)}° · 保存時のMEKF角 ${format(reference.abs_pitch_deg)}°。仕事制御の原点は絶対角0°です。`
      : '比較用の姿勢は未保存です。仕事に基づく制御の開始には保存不要です。';
  const motionStop = walkingAdmissionTrial(s) && s.state === 'ESTOP' ? foreAftStopText(s.last_error) : '';
  if (motionStop) $('guide').textContent = motionStop + ' ログを保存して状態を確認してください。';
  else if (singleWalkingBuild(s) && !terminal && !s.running && s.ready && !reference.capturing)
    $('guide').textContent = s.foot_control_required && !s.foot_control_ready ? footStartBlockReason(s) : '機体を床に置き、静止した状態で歩行を開始してください。';
  else if (singleWalkingBuild(s) && s.running && s.target_deg === 8 && s.energy_model === 'work_control')
    $('guide').textContent = '歩行測定中です。足角度と胴体の揺れを記録しています。';
  else if (walkingFootFastTrial(s) && !s.running && !terminal && s.ready && !reference.capturing)
    $('guide').textContent = '最初はモータを開始せず、足角度と画像の更新を確認してください。' +
      (s.foot_control_required && !s.foot_control_ready ? ' ±8°を開始できません：' + footStartBlockReason(s) : '');
  else if (s.foot_control_required && !s.running && s.ready && !reference.capturing) $('guide').textContent = s.foot_control_ready
    ? '足のゼロ点と左右の検出を確認しました。機体を静止させて8°試験を開始できます。'
    : '8°試験を開始できません：' + footStartBlockReason(s);
  else if (!s.running && s.ready && !reference.capturing) $('guide').textContent = '仕事に基づく制御はMEKF絶対角0°が基準です。直立基準の保存は不要です。機体を静止させて開始してください。';
  else if (s.running) $('guide').textContent = s.foot_control_required ? walkingTransferTrial(s)
    ? walkingAdmissionTrial(s) ? '測定中。前倒し候補のモデル支持を確認し、範囲外はZEROで再評価します。前後の持続逸脱では入力を停止します。'
      : '測定中。足の認識が欠けたときは、新しい画像と機体の減速条件を確認して戻りを補助します。'
    : '測定中。足角度と機体の揺れを使って支持移動を補助します。' : '測定中。画面は更新されます。足角度は制御入力に使用しません。';
  else if (reference.capturing) $('guide').textContent = '基準を取得しています。機体を動かさずお待ちください。';
  else if (s.downloadable) $('guide').textContent = 'ログを保存してください。次の測定には「ログを消去・次の測定へ」を使います。';
  else if (s.ready) $('guide').textContent = f.zero_ready && f.right_valid && f.left_valid && !stale
    ? '直立姿勢を保ち、測定を開始してください。'
    : '測定を開始できます。カメラ・足マーカーは任意です。足角度が取得できない区間は無効として記録します。';
  else $('guide').textContent = `IMUとモータの準備、直立姿勢を確認してください。足マーカーは開始条件ではありません。pitch基準差 ${format(s.upright?.pitch_error_deg, 1)}°（5°以内）/ 角速度 ${format(s.upright?.gyro_dps, 1)}°/s`;
  $('diagnostic-view').textContent = JSON.stringify(s, null, 2);
  if ($('usb-diag')) $('usb-diag').checked = s.usb_diagnostics === true;
  $('mekf-axes').textContent = s.mekf?.valid && s.mekf.fresh
    ? `前後 roll ${format(s.mekf.roll_deg)}° · 左右 pitch ${format(s.mekf.pitch_deg)}°`
    : 'MEKFの更新を待っています。';
  drawMarkers(f); controls();
}
function refresh(force = false) {
  if (transferRunning || diagnosticInFlight) return;
  if (refreshInFlight) return refreshInFlight;
  if (offlineMode && Date.now() < offlineUntil && !force) { renderOffline(); return; }
  refreshInFlight = refreshStatus(force).finally(() => { refreshInFlight = false; });
  return refreshInFlight;
}
async function refreshStatus(force) {
  const generation = offlineGeneration;
  const path = statusRequestPath(force);
  let received = false;
  try {
    const s = await request(path, {timeout: 2500}); received = true;
    if (pendingExportPause && Number.isInteger(s?.boot_id) && Number.isInteger(s?.run_id)) {
      if (s.boot_id === pendingExportPause.boot_id && s.run_id === pendingExportPause.run_id)
        await sendExportPause(pendingExportPause);
      else pendingExportPause = null;
    }
    // A pre-START poll can arrive after START entered quiet mode. Do not let
    // that old READY response restart automatic polling during the run.
    if (generation !== offlineGeneration) { if (offlineMode) renderOffline(); return; }
    if (s?.periodic_run && s.foot_periodic) {
      lastPeriodicStatusAt = Date.now(); lastStatusFailure = null;
      periodicSession = true;
      setOffline(0);
      $('connection').textContent = '接続中 · 測定状態を自動更新';
      $('state').textContent = s.state;
      $('work-start-status').textContent = ['left_transfer_carry_v1', 'left_transfer_carry_v2', 'left_transfer_carry_v3', 'left_transfer_carry_v4', 'left_transfer_carry_v5', 'left_transfer_carry_v6', 'left_transfer_carry_v7', 'event_energy_v1'].includes(s.walking_profile) ? '歩行測定中です。' : '測定中です。';
      renderWalkingProfile(stepEnergyWalking(s) ? stepEnergyProfile(s) : s.walking_profile);
      $('remaining').textContent = format(s.remaining_ms / 1000, 1) + ' s';
      $('pitch').textContent = format(s.pitch_deg) + '°';
      $('current').textContent = `${s.motor_mA} / ${s.actual_mA} mA`;
      $('foot-status').textContent = periodicFootText(s.foot_periodic);
      renderGaitTurn(s.gait_turn);
      for (const id of ['left','right']) {
        const side = s.foot_periodic[id];
        $(id).textContent = Number.isFinite(side.estimated_deg) ? format(side.estimated_deg) + '°（推定）' : '推定無効';
      }
      $('message').textContent = '本体の測定状態を受信しています。';
      $('guide').textContent = '画面は約2秒ごとに本体の値を取得します。';
      $('mekf-axes').textContent = '胴体の左右揺動角を上に表示しています。';
      return;
    }
    if (s?.offline_run === true && Number.isFinite(s.wait_ms)) { setOffline(s.wait_ms); return; }
    const wasOffline = offlineMode;
    periodicSession = false;
    adoptStatus(s); clearOffline(); render(latest);
    if (wasOffline) {
      const message = s.network?.last_error || s.last_error ||
        (s.downloadable ? 'Web表示が復帰しました。ログを保存してください。' : s.command.result || 'Web表示が復帰しました。');
      $('message').textContent = foreAftStopText(message) || message;
    }
  } catch (error) {
    lastStatusFailure = {path, name:error.name, code:error.code ?? null, status:error.status ?? null,
      message:error.message, at:new Date().toISOString()};
    if (offlineMode) { renderOffline(); return; }
    $('connection').textContent = received || error instanceof SyntaxError
      ? '状態データ・画面更新のエラー（自動再試行）'
      : '装置から応答がありません（自動再試行）';
    controls();
  }
}
function statusRequestPath(full = false) {
  return !full && latest?.live_status_supported === true ? '/status.json?view=live' : '/status.json';
}
function adoptStatus(s) {
  if (!s || typeof s.state !== 'string' || typeof s.export_phase !== 'string' ||
      !validInputPercent(s.input_peak_percent) || !validInputCurrent(s.input_current_mA) ||
      !negativeWidthChoices.includes(s.brake_max_ms) ||
      typeof s.peak_adaptation_enabled !== 'boolean' ||
      !s.upright_reference || typeof s.upright_reference.valid !== 'boolean' ||
      typeof s.upright_reference.capturing !== 'boolean' ||
      (s.upright_reference.valid && (!Number.isFinite(s.upright_reference.abs_pitch_deg) ||
        !Number.isInteger(s.upright_reference.revision) || s.upright_reference.revision <= 0)) ||
      !s.foot || !s.upright || !s.command ||
      typeof s.command.pending !== 'boolean' ||
      !Number.isInteger(s.command.completed) || !Number.isInteger(s.command.submitted) ||
      ['running', 'ready', 'downloadable', 'controller_fresh'].some(key => typeof s[key] !== 'boolean'))
    throw new Error('装置の状態データが不完全です');
  latest = s; lastSeen = Date.now(); lastStatusFailure = null;
  if (poseSession && !poseSaved) {
    poseSession.trace.push(JSON.parse(JSON.stringify({client_time_ms:Date.now(), boot_id:s.boot_id,
      run_id:s.run_id, revision:s.revision, state:s.state, mekf:s.mekf, controller_fresh:s.controller_fresh,
      foot:{sequence:s.foot.sequence, age_ms:s.foot.age_ms, right_deg:s.foot.right_deg, left_deg:s.foot.left_deg,
        right_x:s.foot.right_x, left_x:s.foot.left_x, right_valid:s.foot.right_valid, left_valid:s.foot.left_valid}})));
    if (poseSession.trace.length > PoseComparison.limits.max_trace) { poseSession.trace.shift(); ++poseSession.trace_dropped; }
  }
}
function statusPollDelayMs() {
  if (latest?.foot_periodic || periodicSession) return 2000;
  const idleFast = walkingFootFastTrial(latest) && latest?.state === 'READY_TO_MEASURE' &&
    latest?.ready && !latest.running && !lastStatusFailure && lastSeen && Date.now() - lastSeen < 2000 &&
    !offlineMode && !transferRunning && !previewRunning && !poseRunning && !commandInFlight;
  return idleFast ? 100 : 800;
}
async function poll() {
  try { await refresh(); }
  catch (error) { $('connection').textContent = '画面更新のエラー（自動再試行）'; }
  finally { setTimeout(poll, statusPollDelayMs()); }
}
function renderWalkingProfile(profile) {
  if (profile === 'step_energy_grid_v3' || profile === 'step_energy_rocker_work_v7') {
    const small = profile === 'step_energy_grid_v3' && fixedSmallSway();
    $('run-target').textContent = small ? stepGoalText() : stepGoalText({walking_profile:profile});
    $('run-model').textContent = small
      ? '静止姿勢を基準に、揺れの目標を1.7°相当で一定に保ちます。実際の角度は床や荷重の移り方で変わります。'
      : '静止姿勢を基準に小さく揺れ始め、左右の揺れに必要なエネルギーを徐々に増やします。';
    $('run-percent').textContent = profile === 'step_energy_grid_v3'
      ? '黒帯の向きと中心位置で進路を補正します。黒帯が見えない間はジャイロを使います。両足を検出した最後の画像が250 msより古くなると通電を止めます。'
      : '左右の折り返しでの方位の平均を使い、揺れの中心を調節します。';
    $('run-adaptation').textContent = '左右の足の振り出し量から、次に加える仕事を調節します。表示値は床上の歩幅とは異なります。';
    $('run-brake').textContent = small && latest?.diagnostic_build_id?.endsWith('cadence45d')
      ? '始動時は最大260 mA。左右の折り返しを確認後は最大400 mA。通常は5 msごとに最大30 mAずつ変更し、制動、回転数制限と停止を優先します。'
      : small ? '最大260 mA。通常の指令変化は5 msごとに最大30 mA。制動、回転数制限と停止を優先します。'
      : '始動時は最大340 mA。通常上限は800 mA。455～550 rpmで同方向の指令を絞ります。';
    return;
  }
  const gridEnergy = profile === 'step_energy_grid_v1' || profile === 'step_energy_grid_v2';
  if (profile === 'step_energy_rocker_work_v5' || profile === 'step_energy_rocker_work_v6' || gridEnergy) {
    $('run-target').textContent = '遊脚の振り出し基準3.9 mm（機上の足角から換算）';
    $('run-model').textContent = '揺れのエネルギー不足に応じて加勢し、運動エネルギーが過大なら角速度に逆らう向きに通電します。';
    if (profile === 'step_energy_grid_v2' || profile === 'step_energy_rocker_work_v6')
      $('run-model').textContent = '中央へ戻るときに不足する仕事を補い、外へ傾くときは後傾の予測に応じて加勢を弱めます。振れ過ぎには制動をかけます。';
    $('run-percent').textContent = '左右の折り返しで得た方位の平均を使って揺れの中心を調節します。';
    if (gridEnergy) $('run-percent').textContent = profile === 'step_energy_grid_v2' || /grid45m$/.test(latest?.diagnostic_build_id)
      ? '黒帯の向きと中心位置で目標方位を補正します。追跡が途切れても歩行は続きます。'
      : '方眼追従試験。開始時に選んだ白線の位置で目標方位を補正します。追跡が途切れても歩行は続きます。';
    $('run-adaptation').textContent = '左右それぞれの足で直前の振り出し量と基準との差を、次の一歩の仕事に反映します。';
    $('run-brake').textContent = '始動時は最大580 mA。通常上限は800 mAで、ホイールは455～550 rpmで同方向の指令を絞ります。';
  } else if (profile === 'step_energy_support_work_v4') {
    $('run-target').textContent = '遊脚の振り出し基準3.9 mm（足角から換算）';
    $('run-model').textContent = '胴体の揺れのエネルギーと左右の足の振れ幅から、ホイールの仕事を求めます。';
    $('run-percent').textContent = '中央の手前で折り返し、ホイールの回転に余裕があれば、腰の前進を待たずに同じ支持足への荷重移動を続けます。';
    $('run-adaptation').textContent = '腰の推定前進速度、選んだ支持側、電流をRWLOGに記録します。';
    $('run-brake').textContent = '前後の姿勢はIMUで監視します。';
  } else if (profile === 'step_energy_whole_body_v3') {
    $('run-target').textContent = '遊脚の前振れの基準3.9 mm（機上の足角から換算）';
    $('run-model').textContent = '胴体の揺れに必要なエネルギーと現在のエネルギーから、ホイールの仕事を求めます。';
    $('run-percent').textContent = '足の前振れと胴体の折り返しに合わせて、荷重を移す側を切り替えます。';
    $('run-adaptation').textContent = '機上の足角とIMUから腰の前進速度を推定し、外向きに加える仕事を調節します。';
    $('run-brake').textContent = '始動時の加勢は最大580 mA。実際の揺れと足の前振れに応じて上限を広げます。';
  } else if (profile === 'step_energy_frozen_v1' || profile === 'step_energy_transfer_v2') {
    $('run-target').textContent = '足の前後差の目標8 mm · 胴体のエネルギー基準7.3°';
    $('run-model').textContent = '胴体の位置・運動エネルギー、足の前後差、旋回からホイールに必要な仕事を求めます。';
    $('run-percent').textContent = profile === 'step_energy_transfer_v2'
      ? '左右の前振れと胴体の戻りに合わせて歩調を上げます。中央への戻りが遅れたときは、旋回補正を弱めて戻るための仕事を残します。'
      : '5 msごとに位相と必要な仕事から電流指令を更新します。';
    $('run-adaptation').textContent = '右傾と左傾で、目標と実測ピークのエネルギー差を補償します。';
    $('run-brake').textContent = '電流指令の上限は±800 mA。輪速が同方向に455～550 rpmに達すると加速指令を絞ります。';
  } else if (profile === 'v14_small_step') {
    $('run-percent').textContent = 'v14式 小歩幅。胴体角と角速度から前倒し時点を決めます。';
    $('run-model').textContent = '次のピークに必要な仕事から通電幅を選びます。';
    $('run-brake').textContent = '前倒し入力は最長15 msです。';
    $('run-adaptation').textContent = '左右のピークをエネルギー計算に使います。';
  } else if (profile === 'event_energy_v1') {
    $('run-model').textContent = '左右それぞれで、次の支持までに不足する仕事から通電時間を決めます。';
    $('run-percent').textContent = '足角度と胴体の減速を使い、中心通過時に残りの仕事を計算します。';
  } else if (profile === 'left_transfer_carry_v6' || profile === 'left_transfer_carry_v7') {
    $('run-model').textContent = profile === 'left_transfer_carry_v7'
      ? '追加通電は観測した減速と残留電流から決め、次の支持へ移るための通電時間も見積もります。'
      : '補助の後も中心へ届くかを胴体角と角速度から見直し、足りない仕事を残り時間で補います。';
    $('run-percent').textContent = '測定中に片側で揺れが止まった場合は、胴体と両足の状態を確認して中心へ揺り戻します。';
  } else if (profile === 'left_transfer_carry_v5') {
    $('run-model').textContent = '左へ戻る途中でも次の支持までに必要な仕事を測り直し、勢いが足りたら通電を切り上げます。';
    $('run-percent').textContent = '足角と胴体角速度を使って中心の手前から補助します。';
  } else if (profile === 'left_transfer_carry_v4') {
    $('run-model').textContent = '中心を越えるための補助と、中心通過後の主入力に仕事を配分します。';
    $('run-percent').textContent = '足の姿勢と胴体の戻り方から必要な通電時間を計算します。';
  } else if (profile === 'left_transfer_carry_v3') {
    $('run-model').textContent = '右への振り過ぎを抑え、左補助の後も中心に届くか再計算します。';
    $('run-percent').textContent = '左へ進む速度が再び落ちたときは、残った通電時間で不足する仕事を補います。';
  } else if (profile === 'left_transfer_carry_v2') {
    $('run-model').textContent = '左支持に移った後も揺れが続くよう、中心を越える前後の仕事を配分します。';
    $('run-percent').textContent = '左に戻れたときの胴体速度と通電時間を使って、失速時の補助幅を選びます。';
  } else if (profile === 'left_transfer_carry_v1') {
    $('run-model').textContent = '左支持に移った後も揺れが続くよう、補助する仕事を見積もります。';
    $('run-percent').textContent = '足姿勢と胴体の減速から、受け足の円弧まで進むための通電幅を選びます。';
  } else if (profile === 'left_return_prediction_v1') {
    $('run-model').textContent = '左への支持移行を予測する条件で測定しています。';
    $('run-percent').textContent = '足姿勢と胴体の減速から、次の支持に向けた補助の開始と仕事量を決めます。';
  } else if (profile === 'left_return_history_v1') {
    $('run-model').textContent = '左への戻りを補正する条件で測定しています。';
    $('run-percent').textContent = '左の円弧端まで戻れた2回を参照し、不足する仕事に応じて補助幅を選びます。';
  } else if (profile === 'right_arrival_v1') {
    $('run-model').textContent = '右へ中心を通るとき、実走から求めた到達エネルギーで起動中の主入力を調整します。';
    $('run-percent').textContent = '左への支持移行では、失速を予測したときに補助します。';
  } else if (profile === 'turn3') {
    $('run-percent').textContent = 'turn3 支持移行。左へ戻るときの補助と、中心通過後の主入力を選びます。';
  }
}
async function startOfflineRun(isBatchPackage = false, forcedModel = null, workTarget = 8) {
  if (commandInFlight || offlineMode) return;
  if (forcedModel === 'work_control' && workTarget === 8 && $('work-start').disabled) return;
  const extendedPackage = forcedModel === 'bridge_probe_extended';
  const positiveCurrentPackage = forcedModel === 'bridge_probe_positive_current';
  const batchPackage = isBatchPackage || extendedPackage || positiveCurrentPackage;
  const workPackage = (forcedModel || $('energy-model').value) === 'work_control';
  const inversePackage = !isBatchPackage && (forcedModel || $('energy-model').value) === 'bridge_inverse';
  const target = workPackage ? Number(workTarget) : batchPackage || inversePackage ? 8 : Number($('target').value);
  if (!targetChoices.includes(target)) {
    $('message').textContent = '目標角度を8°・10°・12°から選択してください。'; return;
  }
  const angleText = batchPackage || workPackage ? '0' : $('input-percent').value.trim();
  const inputPercent = Number(angleText);
  if (!angleText || !validInputPercent(inputPercent)) {
    $('message').textContent = 'ZEROクロス設定を確認してください。'; return;
  }
  const currentText = $('input-current').value.trim();
  const inputCurrentMa = batchPackage || inversePackage || workPackage ? 300 : Number(currentText);
  if ((!batchPackage && !inversePackage && !workPackage && !currentText) || !validInputCurrent(inputCurrentMa)) {
    $('message').textContent = '指令電流を100〜1200 mAの範囲で10 mA刻みで設定してください。'; return;
  }
  const energyModel = isBatchPackage ? 'bridge_probe_batch' : (forcedModel || $('energy-model').value);
  if (!['bridge', 'bridge_inverse', 'work_control', 'bridge_probe_batch', 'bridge_probe_extended', 'bridge_probe_positive_current', 'quadratic'].includes(energyModel)) {
    $('message').textContent = '予測式を選択してください。'; return;
  }
  const brakeMaxMs = positiveCurrentPackage ? 50 : extendedPackage ? 40 : workPackage ? 40 : isBatchPackage || inversePackage ? 25 : energyModel === 'bridge' ? 0 : Number($('brake-max').value);
  if (!(positiveCurrentPackage ? [50] : extendedPackage ? [40] : workPackage ? [40] : isBatchPackage || inversePackage ? [25] : brakeChoices).includes(brakeMaxMs)) {
    $('message').textContent = '負側ブレーキ上限を0・20・50 msから選択してください。'; return;
  }
  const adaptationValue = batchPackage || inversePackage || workPackage ? '0' : $('peak-adaptation').value;
  if (!['0', '1'].includes(adaptationValue)) {
    $('message').textContent = '予測誤差の学習補正の設定を確認してください。'; return;
  }
  requestedAdaptation = adaptationValue === '1';
  requestedTargetDeg = target;
  requestedInputPercent = inputPercent;
  requestedInputCurrentMa = inputCurrentMa;
  requestedBrakeMaxMs = brakeMaxMs;
  requestedEnergyModel = energyModel;
  const runLabel = positiveCurrentPackage ? '正側300・350・400 mAの一括実験' : extendedPackage ? '負側30・35・40 msの一括実験' : isBatchPackage ? '負側5条件の一括実験' :
    workPackage && target === 8 ? '歩行測定' :
    workPackage ? 'ホイール仕事に基づく制御' : inversePackage ? '固定脚・負側のエネルギー制御' : '左右揺動エネルギー制御';
  const reverseStart = workPackage && target === 8 && selectableStartDirection() && $('start-direction').value === 'reverse';
  const startPath = reverseStart ? '/start-energy-control-autonomous/reverse' : '/start-energy-control-autonomous';
  const startDirectionText = workPackage && target === 8 && selectableStartDirection() ? (reverseStart ? '逆始動' : '通常始動') : '';
  const runSettings = workPackage && target === 8 && stepEnergyWalking() ? stepGoalText() : `目標${target}°・${inputCurrentMa} mA`;
  commandInFlight = true; setOffline(latest?.foot_periodic ? 0 : (batchPackage || workPackage ? 50000 : 30000)); $('message').textContent = `${runLabel}（${runSettings}）の開始要求を送信中…`;
  try {
    await request(`${startPath}?target_deg=${target}&input_peak_percent=${inputPercent}&input_current_mA=${inputCurrentMa}&brake_max_ms=${brakeMaxMs}&peak_adaptation=${adaptationValue}&energy_model=${energyModel}`, {method:'POST', kind:'text'});
    $('message').textContent = `${runLabel}（${runSettings}）の開始要求を受け付けました。Web休止後に本体が開始条件を確認します。Wi-Fi接続と画面をそのまま保ってお待ちください。`;
    if (latest?.foot_periodic) $('message').textContent = `${startDirectionText ? startDirectionText + 'の' : ''}開始要求を受け付けました。この画面に測定状態を表示します。`;
  } catch (error) {
    if (/^\d{3}:/.test(error.message)) { clearOffline(); await refresh(); }
    $('message').textContent = `開始結果の確認: ${error.message}。Web復帰後に本体の結果を確認します。`;
  } finally { commandInFlight = false; controls(); }
}
async function command(path) {
  const referenceCapture = path === '/upright-reference/capture' || path.startsWith('/lateral-cg/');
  commandInFlight = true; controls(); $('message').textContent = referenceCapture
    ? '今の姿勢を約2秒間保ってください。基準を取得して保存します。' : '要求を送信中…';
  const before = latest?.command?.submitted ?? 0;
  try {
    await request(path, {method: 'POST', kind: 'text'});
    for (let i = 0; i < (referenceCapture ? 30 : 12); ++i) {
      const s = await request('/status.json'); adoptStatus(s); render(s);
      if (!s.command.pending && (s.command.completed > before || path === '/stop')) {
        $('message').textContent = referenceCapture ? referenceResultMessage(s.command.result) :
          s.command.result || '要求を処理しました'; return;
      }
      await nap(150);
    }
    $('message').textContent = '処理結果を確認中です。状態表示を確認してください。';
  } catch (error) {
    $('message').textContent = `通信結果が未確認です。状態を確認してください: ${error.message}`;
  } finally { commandInFlight = false; controls(); }
}
function referenceResultMessage(result) {
  const messages = {
    lateral_cg_saved:'重心ずれの初期値を保存しました。仕事に基づく制御では、この値から動作中の自動補正を始めます。',
    lateral_cg_save_failed:'重心ずれを保存できませんでした。停止状態と直立基準を確認してください。',
    lateral_cg_shift_invalid:'重心ずれは−2～＋2 mmの数値で入力してください。',
    equilibrium_contact_not_identifiable:'この静止角からは重心ずれを特定できません。中央の接地範囲内では静止角だけで求められないため、測定した重心ずれをmmで入力してください。元の設定を保っています。',
    upright_reference_saved:'比較用の姿勢を本体に保存しました。仕事に基づく制御の原点はMEKF絶対角0°のままです。',
    upright_reference_requires_stopped:'測定を停止してから基準を取得してください。',
    upright_reference_hold_still:'静止を確認できませんでした。元の基準を保っています。機体を静止させてやり直してください。',
    upright_reference_pose_moved:'取得中に角度が変わりました。元の基準を保っています。姿勢を保ってやり直してください。',
    upright_reference_imu_not_fresh:'姿勢の更新を確認できませんでした。元の基準を保っています。準備完了後にやり直してください。',
    upright_reference_save_failed:'本体への保存を確認できませんでした。基準を再取得してください。',
    upright_reference_timeout:'基準の取得が完了しませんでした。機体を静止させてやり直してください。',
    upright_reference_cancelled:'基準の取得を中止しました。元の基準を保っています。',
    stopped:'基準の取得を中止しました。元の基準を保っています。'
  };
  return messages[result] || `基準の取得結果：${result || '状態を確認してください'}`;
}
// A cache is optional for one-session downloads. IndexedDB additionally allows
// reload/reconnect resume; every cached chunk is revalidated before reuse.
let cachePromise;
const memoryCache = new Map();
// Persist only the identity and a progress hint. Each packet still has to be
// read from the cache and revalidated against the device's current manifest.
const resumeKey = 'freefoot-interrupted-export-v1';
let interruptedExport = null;
try {
  const entry = JSON.parse(sessionStorage.getItem(resumeKey));
  if (entry && Number.isInteger(entry.boot_id) && Number.isInteger(entry.run_id) &&
      /^[a-f0-9]{16}$/.test(entry.token) && Number.isInteger(entry.crc32) &&
      Number.isInteger(entry.bytes) && entry.bytes <= 9 * 1024 * 1024 &&
      Number.isInteger(entry.prefix) && entry.prefix > 0 && entry.prefix <= entry.bytes)
    interruptedExport = entry;
} catch (_) {}
function saveInterruptedExport(entry) {
  interruptedExport = entry;
  try {
    if (entry) sessionStorage.setItem(resumeKey, JSON.stringify(entry));
    else sessionStorage.removeItem(resumeKey);
  } catch (_) {}
}
function resumableExport() {
  return interruptedExport && !offlineMode && (!latest ||
    (!latest.running && latest.downloadable && latest.boot_id === interruptedExport.boot_id &&
      latest.run_id === interruptedExport.run_id)) ? interruptedExport : null;
}
function sameExport(m, entry) {
  return m?.phase === 'ready' && m.boot_id === entry.boot_id && m.run_id === entry.run_id &&
    m.token === entry.token && m.bytes === entry.bytes && m.crc32 === entry.crc32 &&
    m.chunk_bytes === 4096;
}
function openCache() {
  if (!cachePromise) cachePromise = new Promise(resolve => {
    try {
      const r = indexedDB.open('freefoot-rwlog-v2', 1);
      r.onupgradeneeded = () => r.result.createObjectStore('chunks');
      r.onsuccess = () => resolve(r.result); r.onerror = () => resolve(null); r.onblocked = () => resolve(null);
    } catch { resolve(null); }
  });
  return cachePromise;
}
async function cachePut(key, value) {
  memoryCache.set(key, value);
  const db = await openCache(); if (!db) return;
  await new Promise(resolve => {
    try {
      const tx = db.transaction('chunks', 'readwrite');
      tx.objectStore('chunks').put(value, key);
      tx.oncomplete = resolve; tx.onabort = resolve; tx.onerror = resolve;
    } catch {
      cachePromise = Promise.resolve(null);
      resolve();
    }
  });
}
async function restoreCache(token) {
  const prefix = token + ':';
  for (const key of memoryCache.keys()) if (!key.startsWith(prefix)) memoryCache.delete(key);
  const db = await openCache(); if (!db) return;
  await new Promise(resolve => {
    try {
      const tx = db.transaction('chunks', 'readwrite'), r = tx.objectStore('chunks').openCursor();
      r.onsuccess = () => {
        const cursor = r.result;
        if (!cursor) return;
        if (!String(cursor.key).startsWith(prefix)) cursor.delete();
        else if (!memoryCache.has(cursor.key)) memoryCache.set(cursor.key, cursor.value);
        cursor.continue();
      };
      tx.oncomplete = resolve; tx.onabort = resolve; tx.onerror = resolve;
    } catch { cachePromise = Promise.resolve(null); resolve(); }
  });
}
function validateChunk(bytes, offset, length) {
  if (!(bytes instanceof Uint8Array) || bytes.byteLength !== length + 16) throw new Error('チャンク長の不一致');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (view.getUint32(0, true) !== 0x31484346 || view.getUint32(4, true) !== offset || view.getUint32(8, true) !== length)
    throw new Error('チャンク識別情報の不一致');
  if (crc32(bytes.subarray(16)) !== view.getUint32(12, true)) throw new Error('チャンクCRC不一致');
  return bytes.subarray(16);
}
function exportPackets(bytes, offset, length, chunkBytes) {
  const count = Math.ceil(length / chunkBytes);
  if (bytes.length !== length + 16 * count) throw new Error('チャンク長の不一致');
  const packets = [];
  for (let at = 0; length; ) {
    const n = Math.min(chunkBytes, length);
    const packet = count === 1 ? bytes : bytes.slice(at, at + n + 16);
    validateChunk(packet, offset, n);
    packets.push(packet);
    at += n + 16;
    offset += n;
    length -= n;
  }
  return packets;
}
async function streamExportPackets(response, waiting, offset, length, chunkBytes, commit, headerWaitMs) {
  // These are advertised HTTP body lengths, including incomplete responses and retries.
  const encoding = response.headers?.get('Content-Encoding') ?? '';
  const gzipReason = response.headers?.get('X-RWLOG-Gzip');
  if (gzipReason) {
    const reasons = transferDiagnostic.stream_encoding_reasons;
    const key = ['gzip_tail','gzip_heap','no_workspace','no_gain','codec_error','identity_not_negotiated'].includes(gzipReason) ? gzipReason : 'other';
    reasons[key] = (reasons[key] || 0) + 1;
    transferNote({stream_last_encoding_reason:key});
  }
  const size = response.headers?.get('Content-Length');
  const lengthKnown = typeof size === 'string' && /^\d+$/.test(size) && Number.isSafeInteger(Number(size));
  transferNote({
    stream_responses:transferDiagnostic.stream_responses + 1,
    stream_gzip_responses:transferDiagnostic.stream_gzip_responses + Number(/(?:^|,)\s*gzip\s*(?:,|$)/i.test(encoding)),
    stream_length_advertised_responses:transferDiagnostic.stream_length_advertised_responses + Number(lengthKnown),
    stream_advertised_wire_bytes:transferDiagnostic.stream_advertised_wire_bytes + (lengthKnown ? Number(size) : 0)
  });
  if (!response.body?.getReader) {
    const error = new Error('このブラウザでは段階的な受信に対応していません。');
    error.code = 'reader_unavailable'; throw error;
  }
  const reader = response.body.getReader();
  // Fetch supplies decompressed bytes. A network read can split even the 16-byte header.
  const end = offset + length;
  let packet = new Uint8Array(16 + Math.min(chunkBytes, length)), filled = 0;
  let packetBudget = exportPolicy.packetWaitMs, networkWaitMs = headerWaitMs;
  try {
    for (;;) {
      transferCheck();
      waiting(true, packetBudget);
      const readStarted = Date.now();
      const {value, done} = await reader.read();
      const readWaitMs = Math.max(0, Date.now() - readStarted);
      packetBudget -= readWaitMs;
      networkWaitMs += readWaitMs;
      waiting(false); // Exclude local validation and IndexedDB writes from the network budget.
      if (done) break;
      if (!value.length) continue;
      for (let i = 0; i < value.length;) {
        if (offset === end) throw new Error('チャンク長の不一致');
        const n = Math.min(packet.length - filled, value.length - i);
        packet.set(value.subarray(i, i+n), filled); i += n; filled += n;
        if (filled === packet.length) {
          validateChunk(packet, offset, Math.min(chunkBytes, end-offset));
          packetBudget = exportPolicy.packetWaitMs;
          offset += filled - 16;
          if (offset < end) {
            await commit(packet);
            packet = new Uint8Array(16 + Math.min(chunkBytes, end-offset));
            filled = 0;
          }
        }
      }
    }
    if (offset !== end) throw new Error('チャンク長の不一致');
    await commit(packet); // Check the response terminator before publishing its last packet.
    return networkWaitMs;
  } catch (error) {
    // An invalid body may still own the walker's only active HTTP connection.
    reader.cancel().catch(() => {});
    throw error;
  } finally { reader.releaseLock(); }
}
function saveBlob(blob, name) {
  const url = URL.createObjectURL(blob), a = document.createElement('a');
  a.href = url; a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(url), 60000);
}
function expandFootTable(value, observations = null) {
  if (value == null) return value;
  if (Array.isArray(value)) return value;
  const {fields, rows} = value;
  if (!Array.isArray(fields) || !fields.every(f => typeof f === 'string') ||
      new Set(fields).size !== fields.length || !Array.isArray(rows) ||
      rows.some(row => !Array.isArray(row) || row.length !== fields.length))
    throw new Error('足角度テーブルの形式が不正です');
  const frames = rows.map(row => Object.fromEntries(fields.map((field,i) => [field,row[i]])));
  if (observations != null) {
    if (observations.version !== 1 || !Array.isArray(observations.rows)) throw Error('Invalid foot observations');
    // v20 records every receipt in the raw rows; older files only have the
    // sparse supplemental table. Do not erase the additional v20 timestamps.
    for (const f of frames)
      if (!Number.isSafeInteger(f.control_observed_us) || f.control_observed_us <= 0) f.control_observed_us = null;
    const seen = new Set();
    for (const row of observations.rows) {
      if (!Array.isArray(row) || row.length !== 2 || !Number.isSafeInteger(row[0]) ||
          row[0] < 0 || row[0] >= frames.length || seen.has(row[0]) ||
          !Number.isSafeInteger(row[1]) || row[1] < 0 || !Number.isSafeInteger(frames[row[0]].delivered_us) ||
          !Number.isSafeInteger(frames[row[0]].delivered_us + row[1])) throw Error('Invalid foot observation row');
      frames[row[0]].control_observed_us = frames[row[0]].delivered_us + row[1];
      seen.add(row[0]);
    }
  }
  return frames;
}
async function sendExportPause(session) {
  try {
    await request(`/export/pause?client=${session.client}&boot_id=${session.boot_id}&run_id=${session.run_id}`,
      {method:'POST', kind:'text', timeout:2000});
  } catch (error) {
    // Keep a lost pause until a status poll succeeds. A different run or
    // newer download on this board has already discarded this session.
    if (error.status !== 409) return;
  }
  if (pendingExportPause === session) pendingExportPause = null;
}
function transferCheck() {
  if (cancelTransfer) throw new Error('一時停止しました。取得・再開で続けられます。');
}
function waitForTransfer(ms) {
  const signal = transferAbort.signal;
  if (signal.aborted) return;
  return new Promise(resolve => {
    const done = () => { clearTimeout(timer); signal.removeEventListener('abort', done); resolve(); };
    const timer = setTimeout(done, ms);
    signal.addEventListener('abort', done, {once:true});
  });
}
function transferNote(values) {
  if (transferDiagnostic) Object.assign(transferDiagnostic, values, {updated_at:new Date().toISOString()});
}
function diagnosticSnapshot() {
  const now = Date.now();
  return {...latest, browser_status:{last_received_at:lastSeen ? new Date(lastSeen).toISOString() : null,
    age_ms:lastSeen ? Math.max(0, now-lastSeen) : null, snapshot_is_cached:true,
    last_periodic_received_at:lastPeriodicStatusAt ? new Date(lastPeriodicStatusAt).toISOString() : null,
    last_failure:lastStatusFailure},
    browser_transfer:transferDiagnostic, browser_saved_at:new Date(now).toISOString()};
}
async function diagnosticSnapshotWithDetails() {
  const snapshot = diagnosticSnapshot();
  if (latest?.live_status_supported !== true || offlineMode || transferRunning || diagnosticInFlight)
    return snapshot;
  diagnosticInFlight = true; controls();
  try {
    if (refreshInFlight) await refreshInFlight;
    const detail = await request('/status.json', {timeout:2500});
    // Preserve the cached snapshot and its original age; never mix a later
    // full response (possibly another boot/run) into its dynamic fields.
    snapshot.device_detail = detail;
    snapshot.detail_fetch = {ok:true, at:new Date().toISOString(),
      same_boot:detail.boot_id === snapshot.boot_id, same_run:detail.run_id === snapshot.run_id};
  } catch (error) {
    snapshot.detail_fetch = {ok:false, at:new Date().toISOString(), message:error.message};
  } finally { diagnosticInFlight = false; controls(); }
  return snapshot;
}
async function exportRequest(path, options, label, validate = value => value, tryOnce = false) {
  // Allow a stopped device time to recover its transport. The first firmware
  // with recovery predates the status capability flag.
  const hasWifiRecovery = latest?.wifi_export_recovery === true ||
    latest?.diagnostic_build_id === 'walking-support-transfer-v39-webfix2';
  const canResume = hasWifiRecovery && transferDiagnostic?.phase === 'chunks';
  const deadline = Date.now() + (canResume ? 180000 : 70000);
  for (let attempt = 1; ; ++attempt) {
    transferCheck();
    transferNote({request:path, attempt, request_started_at:new Date().toISOString()});
    if (transferDiagnostic.phase === 'chunks') transferNote({chunk_requests:transferDiagnostic.chunk_requests + 1});
    try {
      const value = await request(path, {timeout:exportPolicy.requestTimeoutMs, ...options, signal:transferAbort?.signal});
      transferCheck();
      return validate(value);
    } catch (error) {
      transferNote({last_failure:{path, attempt, name:error.name, code:error.code ?? null,
        status:error.status ?? null, message:error.message, at:new Date().toISOString()}});
      transferCheck();
      const preparingRun = path.split('?')[0] === '/export/prepare' && error.status === 409 && error.responseText === 'run_preparing';
      const permanent = !preparingRun && Number.isInteger(error.status) && error.status >= 400 && error.status < 500 &&
        ![408,429].includes(error.status);
      const linkLost = error.name === 'TypeError' || error.code === 'request_timeout' || error.code === 'packet_timeout';
      const busy = [408,429,502,503,504].includes(error.status);
      const maxAttempts = canResume && (linkLost || busy) ? 20 :
        hasWifiRecovery && linkLost ? 9 : exportPolicy.maxAttempts;
      if (tryOnce || permanent || attempt >= maxAttempts || Date.now() >= deadline) throw error;
      transferNote({retries:transferDiagnostic.retries + 1});
      $('transfer').textContent = `${label} · 通信を再試行 ${attempt}/${maxAttempts - 1}`;
      await waitForTransfer(Math.min(1000 * 2 ** (attempt - 1), 12000, deadline - Date.now()));
    }
  }
}
async function download() {
  if (transferRunning || diagnosticInFlight || commandInFlight || previewRunning || poseRunning) return;
  const resume = !statusFresh() && resumableExport();
  transferRunning = true; cancelTransfer = false; controls();
  transferAbort = new AbortController();
  const source = resume || latest;
  const session = source?.wifi_export_recovery === true && Number.isInteger(source.boot_id) && Number.isInteger(source.run_id)
    ? {client:Math.floor(Math.random() * 0xffffffff) + 1, boot_id:source.boot_id, run_id:source.run_id} : null;
  let prepareSent = false;
  transferDiagnostic = {revision:'resumable_export_stream_v5', phase:'prepare',
    started_at:new Date().toISOString(), boot_id:source?.boot_id ?? null, run_id:source?.run_id ?? null,
    confirmed_bytes:0, cached_bytes:0, received_bytes:0, retries:0, chunk_requests:0,
    stream_responses:0, stream_gzip_responses:0, stream_length_advertised_responses:0, stream_advertised_wire_bytes:0,
    stream_encoding_reasons:{},
    manifest:null, last_failure:null};
  try {
    if (resume) {
      transferNote({phase:'resume_probe', retained_prefix_bytes:resume.prefix});
      $('progress').max = resume.bytes;
      $('progress').value = resume.prefix;
      $('transfer').textContent = '通信を再確認しています。取得済みのログと本体のログを照合中…';
    } else {
      $('progress').value = 0;
      $('transfer').textContent = 'ログを確定中…';
    }
    // A poll may already hold the device's single HTTP client when clicked.
    if (refreshInFlight) await refreshInFlight;
    transferCheck();
    if ((!resume || latest) && ((transferDiagnostic.boot_id != null && latest?.boot_id !== transferDiagnostic.boot_id) ||
        (transferDiagnostic.run_id != null && latest?.run_id !== transferDiagnostic.run_id))) {
      transferNote({source_lost:true});
      throw new Error('選択した測定から本体または測定番号が変わりました。');
    }
    if (resume) {
      const observed = await exportRequest('/export/manifest', {timeout:4000}, '取得元を再確認', undefined, true);
      if (!sameExport(observed, resume))
        throw new Error('以前のログと一致する本体の確定済みログを確認できません。');
      transferNote({phase:'prepare'});
    }
    if (session) pendingExportPause = null;
    const preparePath = session ? `/export/prepare?client=${session.client}` : '/export/prepare';
    prepareSent = true;
    await exportRequest(preparePath, {method:'POST', kind:'text'}, 'ログ確定の開始');
    transferNote({phase:'manifest'});
    const waitStarted = Date.now();
    let m;
    do {
      transferCheck();
      if (Date.now() - waitStarted >= exportPolicy.buildWaitMs)
        throw new Error('本体のログ確定が120秒以内に完了しませんでした。診断JSONを保存してください。');
      m = await exportRequest('/export/manifest', {}, 'ログ確定状況の確認');
      transferNote({manifest:m});
      if ((m.boot_id != null && transferDiagnostic.boot_id != null && m.boot_id !== transferDiagnostic.boot_id) ||
          (m.run_id != null && transferDiagnostic.run_id != null && m.run_id !== transferDiagnostic.run_id) ||
          m.phase === 'empty' || (resume && !sameExport(m, resume))) {
        transferNote({source_lost:true, observed_boot_id:m.boot_id ?? null, observed_run_id:m.run_id ?? null});
        throw new Error('取得元のログが一致しません。本体の再起動・接続先や測定番号の変更・ログ消去の可能性があります。診断JSONを保存してください。');
      }
      if (m.phase === 'error') throw new Error(m.error);
      if (m.phase !== 'ready') {
        $('transfer').textContent = m.bytes ? `ログCRC計算中 ${m.hashed_bytes} / ${m.bytes} bytes` :
          `ログ付加情報を作成中 ${m.metadata_bytes ?? 0} bytes`;
        await waitForTransfer(exportPolicy.pollMs);
      }
    } while (m.phase !== 'ready');
    if (!/^[a-f0-9]{16}$/.test(m.token) || !Number.isInteger(m.bytes) || m.bytes < 114 || m.bytes > 9 * 1024 * 1024 || m.chunk_bytes !== 4096)
      throw new Error('ログ仕様が一致しません。ページを更新してください。');
    transferCheck();
    if (interruptedExport && !sameExport(m, interruptedExport)) saveInterruptedExport(null);
    await restoreCache(m.token);
    transferNote({phase:'chunks'});
    const file = new Uint8Array(m.bytes); $('progress').max = m.bytes; $('progress').value = 0;
    let group = m.chunks_per_response === 4 ? 4 : 1;
    let streamEnabled = m.stream_chunks === 16 && typeof ReadableStream !== 'undefined';
    let streamLimit = Number.isInteger(m.stream_window_chunks) && m.stream_window_chunks > 0
      ? Math.min(4, m.stream_window_chunks) : 4;
    let streamWindow = Math.min(2, streamLimit), healthyWindows = 0;
    let offset = 0, singleRemaining = 0, failedBatches = 0;
    function reduceStreamWindow(packets) {
      streamLimit = Math.max(1, Math.floor(packets / 2));
      streamWindow = streamLimit;
      healthyWindows = 0;
    }
    async function commit(packet, cached = false) {
      transferCheck();
      const payload = packet.subarray(16);
      if (!cached) await cachePut(`${m.token}:${offset}`, packet);
      file.set(payload, offset);
      offset += payload.length;
      const counter = cached ? 'cached_bytes' : 'received_bytes';
      transferNote({confirmed_bytes:offset, [counter]:transferDiagnostic[counter] + payload.length});
      $('progress').value = offset;
      $('transfer').textContent = `${(100 * offset / m.bytes).toFixed(1)}% · ${offset} / ${m.bytes} bytes`;
    }
    while (offset < m.bytes) {
      transferCheck();
      const length = Math.min(m.chunk_bytes, m.bytes - offset), key = `${m.token}:${offset}`;
      let cached = memoryCache.get(key);
      if (cached) { try { validateChunk(cached, offset, length); } catch { cached = null; } }
      if (cached) {
        await commit(cached, true);
      } else {
        // End a batch before an already retained packet, including after a page reload.
        let requested = length;
        const count = streamEnabled ? streamWindow : (!singleRemaining && failedBatches < 2 ? group : 1);
        while (requested < count * m.chunk_bytes && offset + requested < m.bytes &&
               !memoryCache.has(`${m.token}:${offset + requested}`))
          requested += Math.min(m.chunk_bytes, m.bytes - offset - requested);
        const batched = requested > m.chunk_bytes;
        const path = `/export/chunk?token=${m.token}&offset=${offset}&length=${requested}` +
          (streamEnabled ? '&stream=1' : batched ? '&batch=1' : '');
        try {
          const label = `${offset} bytesまで取得済み`;
          if (streamEnabled) {
            const start = offset, started = Date.now();
            transferNote({stream_window_chunks:streamWindow});
            const networkMs = await exportRequest(path, {timeout:exportPolicy.chunkIdleMs, readBody:(response, waiting) =>
              streamExportPackets(response, waiting, start, requested, m.chunk_bytes, commit, Math.max(0, Date.now() - started))}, label, undefined, true);
            // Only full requests measure the selected window. Count header and reader waits,
            // excluding CRC and local cache writes, so slow storage cannot shrink the radio window.
            const fullWindow = requested === streamWindow * m.chunk_bytes;
            if (fullWindow && networkMs >= exportPolicy.promptWindowMs && streamWindow > 1) {
              reduceStreamWindow(streamWindow);
              transferNote({stream_slow_windows:(transferDiagnostic.stream_slow_windows || 0) + 1,
                stream_slow_at:start, stream_slow_network_ms:networkMs, stream_window_chunks:streamWindow});
            } else if (fullWindow && networkMs < exportPolicy.promptWindowMs) {
              if (++healthyWindows >= 2) {
                streamWindow = Math.min(streamWindow * 2, streamLimit);
                healthyWindows = 0;
              }
            } else healthyWindows = 0;
          } else {
            const packets = await exportRequest(path, {kind:'bytes', timeout:exportPolicy.chunkIdleMs}, label,
              bytes => exportPackets(bytes, offset, requested, m.chunk_bytes), batched);
            for (const packet of packets) await commit(packet);
          }
          if (batched) failedBatches = 0;
          else if (singleRemaining) --singleRemaining;
        } catch (error) {
          transferCheck();
          if (error.status >= 400 && error.status < 500 && ![408,429].includes(error.status)) throw error;
          if (streamEnabled) {
            if (error.code === 'reader_unavailable') streamEnabled = false;
            else {
              // Never retry a failed size in this download. After a partial stream, offset
              // already points at the first unverified packet; cap using the actual request.
              const packetsRequested = Math.ceil(requested / m.chunk_bytes);
              reduceStreamWindow(packetsRequested);
              if (packetsRequested === 1) { streamEnabled = false; group = 1; }
              await waitForTransfer(500);
            }
            transferNote({stream_fallback_at:offset, stream_window_chunks:streamEnabled ? streamWindow : 0,
              stream_fallbacks:(transferDiagnostic.stream_fallbacks || 0)+1});
            continue;
          }
          if (!batched) throw error;
          // Retry this offset as individual packets. After eight successful reads, try a batch
          // again. Two consecutive unsuccessful batches keep this connection in single-packet mode.
          ++failedBatches;
          singleRemaining = 8;
          transferNote({batch_fallback_at:offset, batch_failure:transferDiagnostic.last_failure,
            batch_fallbacks:(transferDiagnostic.batch_fallbacks || 0) + 1});
          continue;
        }
      }
    }
    transferCheck(); transferNote({phase:'verifying'});
    const v = new DataView(file.buffer), crc = crc32(file.subarray(0, file.length - 4));
    if (crc !== m.crc32 || crc !== v.getUint32(file.length - 4, true)) throw new Error('ファイル全体のCRCが一致しません');
    const headerSize = v.getUint16(10, true), metadataLength = v.getUint32(24, true);
    if (headerSize !== 110 || metadataLength > file.length - headerSize - 4) throw new Error('RWLOGヘッダー不一致');
    completedFoot = null; completedFile = file; completedName = m.filename;
    saveBlob(new Blob([file], {type: 'application/octet-stream'}), m.filename);
    saveInterruptedExport(null);
    transferNote({phase:'complete', filename:m.filename});
    const savedMessage = `CRC検証完了 · ${m.bytes} bytes`;
    $('transfer').textContent = savedMessage;
    if (m.completion_ack === true) {
      // Only the browser can confirm the complete file, including cached chunks.
      // An acknowledgement lost after saving must leave the completed file available.
      try {
        await request(`/export/complete?token=${m.token}&crc32=${crc}&run_id=${m.run_id}`,
          {method:'POST', kind:'text', timeout:2500});
        transferNote({completion_ack:true});
      } catch (_) { transferNote({completion_ack:false}); }
    }
    try {
      const metadata = JSON.parse(new TextDecoder().decode(file.subarray(headerSize, headerSize + metadataLength)));
      completedFoot = expandFootTable(metadata.foot_frames ?? null, metadata.foot_control_observations ?? null);
      $('transfer').textContent = `${savedMessage} · 足角度 ${completedFoot?.length ?? 0}行`;
    } catch (error) {
      transferNote({foot_csv_error:error.message});
      $('transfer').textContent = `${savedMessage} · 足角度CSVを作成できませんでした。`;
    }
    calculateWheelWork();
  } catch (error) {
    const failedPhase = transferDiagnostic.phase;
    transferNote({phase:cancelTransfer ? 'paused' : 'error', failed_phase:failedPhase, error:error.message});
    const retained = transferDiagnostic.confirmed_bytes;
    const stage = {prepare:'本体へのログ確定要求', manifest:'ログ確定状況の確認',
      chunks:`ログデータの取得（${retained} bytesから）`, verifying:'取得データの検証'}[failedPhase];
    const progress = retained ? `今回の取得・再開で検証済み${retained} bytes。` : '';
    const manifest = transferDiagnostic.manifest;
    if (failedPhase === 'chunks' && retained && manifest?.phase === 'ready' &&
        Number.isInteger(manifest.boot_id) && Number.isInteger(manifest.run_id) &&
        manifest.boot_id === source?.boot_id && manifest.run_id === source.run_id) {
      const {boot_id,run_id,token,bytes,crc32} = manifest;
      saveInterruptedExport({boot_id,run_id,token,bytes,crc32, prefix:Math.max(retained,
        interruptedExport && sameExport(manifest, interruptedExport) ? interruptedExport.prefix : 0),
        wifi_export_recovery:source.wifi_export_recovery === true});
    }
    if (failedPhase === 'resume_probe') {
      $('transfer').textContent = `再開前の照合 · ${error.message} 同じ機体のWi-Fiに接続し「RWLOGを取得・再開」を押してください。前回は ${resume.prefix} bytes まで検証済みです。端末に残っている部分から再開します。`;
    } else if (transferDiagnostic.source_lost) {
      $('transfer').textContent = `${error.message}（端末に取得済みの部分は保持しますが、失われた本体ログの続きは取得できません。）`;
    } else if (failedPhase === 'manifest' && manifest?.phase === 'error') {
      const bytes = manifest.metadata_bytes;
      const at = Number.isSafeInteger(bytes) && bytes >= 0 ? `（本体で${bytes.toLocaleString('ja-JP')}バイト作成）` : '';
      const reason = /^metadata_/.test(manifest.error) ? `本体でログ付加情報の作成に失敗しました${at}。` :
        `本体でログの確定に失敗しました（${error.message}）。`;
      $('transfer').textContent = reason + 'この測定の転送は始まっていません。電源を入れたまま、同じ測定の「RWLOGを取得・再開」で確定を再試行できます。';
    } else if (failedPhase === 'manifest' || failedPhase === 'prepare') {
      $('transfer').textContent = `${stage} · ${error.message}（今回はログ本体の転送開始前です。）`;
    } else {
      $('transfer').textContent = `${stage} · ${error.message}（${progress}取得済みの部分は再開に利用します。）`;
    }
    if (prepareSent && session && !transferDiagnostic.source_lost) {
      pendingExportPause = session;
      await sendExportPause(session);
    }
  } finally { transferAbort = null; transferRunning = false; controls(); }
}
function footCsv(rows) {
  if (!rows.length) return '';
  const keys = Object.keys(rows[0]);
  const esc = v => v == null ? '' : '"' + String(v).replaceAll('"', '""') + '"';
  return keys.map(esc).join(',') + '\r\n' + rows.map(row => keys.map(k => esc(row[k])).join(',')).join('\r\n') + '\r\n';
}
function validatePreviewManifest(m) {
  if (!m || m.format !== 'gray8' || m.width !== 160 || m.height !== 120 ||
      m.source_width !== 320 || m.source_height !== 240 || m.bytes !== 19200 ||
      !Number.isInteger(m.token) || m.token <= 0 || m.token > 0xffffffff ||
      !Number.isInteger(m.crc32) || m.crc32 < 0 || m.crc32 > 0xffffffff ||
      !Number.isInteger(m.sequence) || !m.right || !m.left)
    throw new Error('画像診断の形式が不正です');
}
function previewReason(reason) {
  return ({detected:'検出', no_frame:'画像なし', low_contrast:'明暗差不足', low_weight:'白領域不足',
    bad_shape:'幅が不適合', ambiguous:'候補が競合', track_jump:'位置が急変', reacquiring:'再捕捉中',
    waiting:'待機中', body_moving:'胴体の静止待ち', marker_invalid:'マーカー確認待ち',
    position_mismatch:'基準位置から外れています', marker_moving:'足の静止待ち',
    collecting:'取得中', ready:'確定'})[reason] ?? '未確認';
}
function drawPreview(m, pixels) {
  const small = document.createElement('canvas'); small.width = m.width; small.height = m.height;
  const smallCtx = small.getContext('2d'), bitmap = smallCtx.createImageData(m.width, m.height);
  for (let i = 0; i < pixels.length; ++i) {
    bitmap.data[i * 4] = bitmap.data[i * 4 + 1] = bitmap.data[i * 4 + 2] = pixels[i];
    bitmap.data[i * 4 + 3] = 255;
  }
  smallCtx.putImageData(bitmap, 0, 0);
  const canvas = $('preview-image'), ctx = canvas.getContext('2d');
  canvas.style.display = 'block'; ctx.imageSmoothingEnabled = false;
  ctx.drawImage(small, 0, 0, canvas.width, canvas.height);
  for (const [side, label] of [['right', 'A / 右足'], ['left', 'B / 左足']]) {
    const c = m[side];
    if (!c.candidates) continue;
    const x = c.x * 2, y = c.scan_y * 2;
    ctx.strokeStyle = ctx.fillStyle = c.valid ? '#43ff9c' : '#ffdc55'; ctx.lineWidth = 2;
    ctx.strokeRect(x - c.width, y - 16, c.width * 2, 32);
    ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI * 2); ctx.stroke();
    ctx.font = 'bold 16px system-ui'; ctx.fillText(label, Math.max(4, Math.min(x + 10, 540)), Math.max(20, y - 22));
    if (c.alternate_x >= 0 && c.alternate_y >= 0) {
      ctx.strokeStyle = '#ffdc55'; ctx.beginPath(); ctx.arc(c.alternate_x * 2, c.alternate_y * 2, 9, 0, Math.PI * 2); ctx.stroke();
    }
  }
}
async function readPreviewPixels(m, cancelled = () => false) {
    const pixels = new Uint8Array(m.bytes);
    for (let offset = 0; offset < m.bytes; offset += 4096) {
      if (cancelled()) throw Error('取得を中止しました');
      const length = Math.min(4096, m.bytes - offset);
      const packet = await request(`/vision/chunk?token=${m.token}&offset=${offset}&length=${length}`, {kind:'bytes'});
      pixels.set(validateChunk(packet, offset, length), offset);
      await nap(20);
    }
    if (crc32(pixels) !== m.crc32) throw new Error('画像全体のCRCが不一致です');
    // Store exact gray pixels plus matching metadata in one downloadable JSON.
    // Never substitute the separately polled live status for this frame.
    let binary = ''; for (const value of pixels) binary += String.fromCharCode(value);
    return {...m, pixels_gray8_base64: btoa(binary)};
}
function showEvidence(evidence) {
    const {pixels_gray8_base64:binary,...m} = evidence;
    const pixels = Uint8Array.from(atob(binary), c => c.charCodeAt(0));
    drawPreview(m, pixels); previewEvidence = evidence;
    const hint = ['FINISHED', 'ESTOP'].includes(latest?.state)
      ? 'カメラ停止中です。保存済みの画像には現在の姿勢は反映されません。'
      : '姿勢を変えたら再取得してください。';
    $('preview-status').textContent = `画像 #${m.sequence} · 取得要求の${format(m.age_ms, 0)} ms前のフレーム · 右 ${previewReason(m.right.reason)} / 左 ${previewReason(m.left.reason)} · ゼロ点 ${previewReason(m.zero_reason)}。${hint}`;
}
async function capturePreview() {
  if (previewRunning || poseRunning || transferRunning || latest?.running) return;
  previewRunning = true; controls(); $('preview-status').textContent = '画像を取得中…';
  try {
    const m = await request('/vision/capture', {method:'POST'});
    validatePreviewManifest(m);
    showEvidence(await readPreviewPixels(m));
  } catch (error) {
    $('preview-status').textContent = `画像取得に失敗しました。${previewEvidence ? '表示と保存の対象は前回の画像です。' : ''}再取得してください: ${error.message}`;
  } finally { previewRunning = false; controls(); }
}
function renderPoses() {
  const tbody = $('pose-rows'); tbody.replaceChildren();
  if (!poseSession?.baseline) return;
  const rows = [{label:'直立基準',comparison:null},...poseSession.poses];
  for (const [i,row] of rows.entries()) {
    const c = row.comparison, tr = document.createElement('tr');
    const notes = {sideways_changed:'左右傾斜あり',outside_range:'設定範囲外',large_tilt:'傾斜大'};
    for (const value of [row.label || `姿勢 ${i}`,
      ...[c?.delta.roll_deg,c?.right_residual_deg,c?.left_residual_deg].map(v => c ? format(v) + '°' : '0.00°'),
      c ? (c.planar_check ? '比較用' : '参考：' + c.flags.map(f => notes[f]).join('・'))
        : '基準']) {
      const td = document.createElement('td'); td.textContent = value; tr.appendChild(td);
    }
    tbody.appendChild(tr);
  }
}
async function capturePose(baseline) {
  controls();
  if ($(baseline ? 'pose-base' : 'pose-add').disabled) return;
  if (baseline) poseSession = {schema:'freefoot-static-poses-v1', created_at:new Date().toISOString(),
    assumptions:['feet_fixed_to_ground','fore_aft_rotation_about_mekf_x'],
    residual_semantics:'delta_foot_body_relative_plus_delta_body_roll; planar approximation, not absolute foot attitude',
    timing_semantics:'camera exposure and delivery-time control snapshot differ; hold each pose stationary',
    trace_semantics:'existing status polls; not a high-rate IMU integration log',
    limits:PoseComparison.limits, baseline:null, poses:[], trace:[], trace_dropped:0};
  poseRunning = true; poseCancelled = false; poseSaved = false; controls();
  const frames = [];
  try {
    for (let i=0;i<PoseComparison.limits.samples;i++) {
      if (i) await nap(PoseComparison.limits.interval_ms);
      if (poseCancelled) throw Error('取得を中止しました');
      if (lastStatusFailure || Date.now()-lastSeen >= 3500 || latest?.running || latest?.state !== 'READY_TO_MEASURE' ||
          !latest.controller_fresh || latest.command.pending) throw Error('接続と待機状態を確認してください');
      $('pose-status').textContent = `その姿勢を保ってください… ${i+1}/${PoseComparison.limits.samples}`;
      const m = await request('/vision/capture', {method:'POST'});
      validatePreviewManifest(m); PoseComparison.validateFrame(m); frames.push(m);
    }
    const summary = PoseComparison.summarize(frames, baseline);
    const comparison = baseline ? null : PoseComparison.compare(poseSession.baseline.summary, summary);
    const last = frames[frames.length-1];
    $('pose-status').textContent = '静止を確認しました。最後の画像を保存しています…';
    const image = await readPreviewPixels(last, () => poseCancelled);
    if (poseCancelled) throw Error('取得を中止しました');
    const record = {label:baseline ? '直立基準' : `姿勢 ${poseSession.poses.length+1}`, summary, comparison, frames, image};
    if (baseline) poseSession.baseline = record; else poseSession.poses.push(record);
    showEvidence(image); renderPoses();
    $('pose-status').textContent = baseline ? '基準を記録しました。足を固定したまま本体を傾け、「この姿勢を追加」を押してください。'
      : `姿勢 ${poseSession.poses.length} を記録しました。次の姿勢を追加するか、比較JSONを保存してください。`;
  } catch (error) {
    $('pose-status').textContent = error.message + ' 取得済みの姿勢は保持しています。';
    if (baseline && !poseSession.baseline) poseSession = null;
  } finally { poseRunning = false; controls(); }
}
$('start').onclick = () => startOfflineRun();
$('inverse-start').onclick = () => startOfflineRun(false, 'bridge_inverse');
$('work-start').onclick = () => startOfflineRun(false, 'work_control', 8);
$('work-start-10').onclick = () => startOfflineRun(false, 'work_control', 10);
$('work-start-12').onclick = () => startOfflineRun(false, 'work_control', 12);
$('probe-batch').onclick = () => startOfflineRun(true);
$('probe-extended').onclick = () => startOfflineRun(false, 'bridge_probe_extended');
$('probe-positive-current').onclick = () => startOfflineRun(false, 'bridge_probe_positive_current');
$('energy-model').onchange = () => {
  if ($('energy-model').value === 'bridge_inverse') {
    $('target').value='8'; $('input-current').value='300';
    $('brake-max').value='0'; $('peak-adaptation').value='0';
  }
  controls();
};
$('upright-reference-capture').onclick = () => command('/upright-reference/capture');
$('cg-capture').onclick = () => command('/lateral-cg/capture');
$('cg-save').onclick = () => {
  const raw = $('cg-shift').value.trim(), mm = Number(raw);
  if (!raw || !Number.isFinite(mm) || Math.abs(mm) > 2) {
    $('message').textContent = referenceResultMessage('lateral_cg_shift_invalid'); return;
  }
  return command('/lateral-cg/set?shift_mm=' + encodeURIComponent(raw));
};
if ($('stop')) $('stop').onclick = () => { poseCancelled = true; return command('/stop'); };
if ($('reconnect')) $('reconnect').onclick = () => refresh(true);
if ($('usb-diag')) $('usb-diag').onchange = async () => {
  const enabled = $('usb-diag').checked;
  commandInFlight = true; controls();
  try {
    await request(`/diagnostics/usb?enabled=${enabled ? 1 : 0}`, {method:'POST', kind:'text'});
    $('message').textContent = enabled ? 'USB診断を有効にしました。' : 'USB診断を停止しました。';
  } catch (error) { $('message').textContent = error.message; }
  finally { commandInFlight = false; await refresh(); }
};
$('clear').onclick = () => command('/clear');
$('download').onclick = download;
$('cancel').onclick = () => { cancelTransfer = true; transferAbort?.abort(); };
$('work-calculate').onclick = calculateWheelWork;
$('work-pulses').onclick = () => saveWheelWorkCsv('pulses');
$('work-intervals').onclick = () => saveWheelWorkCsv('intervals');
$('work-kinematics').onclick = () => saveWheelWorkCsv('kinematics');
$('csv').onclick = () => saveBlob(new Blob(['\ufeff', footCsv(completedFoot)], {type: 'text/csv;charset=utf-8'}), completedName.replace(/\.rwlog$/, '_foot.csv'));
$('preview').onclick = capturePreview;
$('preview-save').onclick = () => saveBlob(new Blob([JSON.stringify(previewEvidence, null, 2)], {type:'application/json'}), `freefoot-vision-diagnostics-${previewEvidence.sequence}.json`);
$('diagnostics').onclick = async () => saveBlob(new Blob([JSON.stringify(await diagnosticSnapshotWithDetails(), null, 2)], {type: 'application/json'}), 'freefoot-diagnostics.json');
$('pose-base').onclick = () => capturePose(true);
$('pose-add').onclick = () => capturePose(false);
$('pose-cancel').onclick = () => { poseCancelled = true; };
$('pose-save').onclick = () => {
  saveBlob(new Blob([JSON.stringify(poseSession, null, 2)], {type:'application/json'}), 'freefoot-pose-comparison.json');
  poseSaved = true; controls();
};
$('pose-reset').onclick = () => {
  if ($('pose-reset').disabled) return;
  poseSession = null; poseSaved = false; renderPoses(); controls();
  $('pose-status').textContent = '胴体と両足を直立させ、基準を取得してください。';
};
try {
  const until = Number(sessionStorage.getItem(offlineKey));
  if (until > Date.now() && until <= Date.now() + 30000) setOffline(until - Date.now());
} catch (_) {}
poll();
