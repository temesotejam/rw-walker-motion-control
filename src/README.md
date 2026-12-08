# 現行歩行ファームウェア

通常の30秒測定は [platformio.ini](../platformio.ini) の `atoms3cam-foot-periodic40` でビルドします。[main.cpp](main.cpp) の `controlStep()` が機体の状態を読み、歩行制御を更新します。

| 変更したいこと | 最初に開くファイル | 現行版の処理 |
|---|---|---|
| 歩行入力のタイミングと強さ | [step_energy_policy.h](walking/step_energy_policy.h) | 姿勢・角速度・両足・方位・輪速から1回の判断で符号付き電流を返します。 |
| 足角の認識と発行 | [foot_observer.cpp](foot_observer.cpp) | 画像から左右の実測角・有効性・時刻を取得します。[periodic_foot_stream.cpp](periodic_foot_stream.cpp) が観測に基づく足角を25 ms周期で発行します。 |
| 測定データの記録と確定 | [psram_logger.cpp](psram_logger.cpp) | 測定中にPSRAMへ記録します。[immutable_export.cpp](immutable_export.cpp) が確定後のログを転送用に保持します。 |
| 測定ページとダウンロード | [web_ui.cpp](web_ui.cpp) | 本体で状態照会とログ取得のHTTP要求を受け付けます。取得・再開を行うブラウザ側の処理は [runtime.js](../web/runtime.js) にあります。 |

胴体の角度は [imu_manager.cpp](imu_manager.cpp) で取得したIMUデータから [MEKF](mekf6.cpp) が推定します。歩行制御が採用した電流指令は [roller485_manager.cpp](roller485_manager.cpp) を通ってホイールへ渡ります。

## ファイル別の役割

本体はヘッダー94件、C/C++の実装30件です。

<a id="walking-control"></a>

| 現在の30秒歩行 | 実装 |
| --- | --- |
| 左右の支持切り替え、支持へ届く前の折り返しと再試行、目標エネルギー、左右別損失、ホイール電流 | [step_energy_policy.h](walking/step_energy_policy.h) · [式と検証](../docs/SUPPORT_TRANSFER_V39.md#physical-stop-step5) |
| 撮影時刻のIMU姿勢と左右足角から、腰の前進速度・予測前後傾を求める | [whole_body_motion.h](walking/whole_body_motion.h) |
| センサーの符号・撮影時刻、5 ms周期、出力許可と停止 | [step_energy_run.cpp](walking/step_energy_run.cpp) |
| 各判断、受付電流、ドライバ書き込み結果のバイナリ記録 | [step_energy_log.h](step_energy_log.h) |

<details>
<summary>過去のパルス制御の5つの計算と実装箇所</summary>

| ファイル | 入力から求めるもの |
| --- | --- |
| [walking/contact_geometry.h](walking/contact_geometry.h) | ① 接地幾何。左右の足角・胴体姿勢から `supportGap()` で足裏の高さ差、`arcEntryDeg()` で受け側円弧の入口を求める。`potential()` は名目円弧上の傾きを位置エネルギーに換算する。 |
| [walking/coast_motion.h](walking/coast_motion.h) | ② 接地までの運動。`Observer::observe()` が足姿勢と戻り途中の胴体角・角速度から減速を検出し、`stoppingDistanceDeg()` が停止までに進める角度を求める。 |
| [walking/coast_motion.h](walking/coast_motion.h) | ③ 到達時の残速。左右とも、進入速度・減速・残り角度から受け足円弧まで惰性で進んだ場合の速度二乗を評価する。 |
| [walking/required_work.h](walking/required_work.h) | ④ 不足仕事。`computePeakWork()` は目標ピークと惰行到達分のエネルギー差を求める。通常の中心通過では `nominalPulseRequest()` が直近の同側ピーク誤差を公称仕事に換算し、`footWork()` が次の中央通過で残る足角の目標誤差を補正仕事に換算する。戻り補助の `energyShortfall()` は受け側までの角度・減速・残したい速度を必要仕事に換算する。`yawWork()` が、連続した2周期のヨーと利用可能なエネルギー余裕から、旋回側で減らす仕事を求める。[左右の足目標](../docs/SUPPORT_TRANSFER_V39.md#foot-placement) · [そろえた足を基準にする旋回制御](../docs/SUPPORT_TRANSFER_V39.md#yaw-energy) |
| [walking/wheel_input.h](walking/wheel_input.h) | ⑤ 通電。`eventAidAllocation()` が先行補助と中心通過で必要な幅を同じ半周期に配分する。`widthForWork()` が電流の立ち上がりを考慮して仕事から通電幅を決める。 |

左足を振るときは、同じ足の前回の戻り角・進入速度・仕事から、次の中央通過に残る左足角を予測します。直前の同方向の通電と胴体ピークを対応づけられれば、仕事の増分をそこからの到達エネルギーの増分に換算します。左足を振れる傾きに届きにくい場合は、次の右側から前借りする通電時間を直前の右側のエネルギー余裕で制限します。失速して2回目の復帰を使う場合は、再接近時と静止時について同じ残り時間で必要仕事をどこまで賄えるかを比較します。[実装中の式と指令比較](../docs/SUPPORT_TRANSFER_V39.md#phase2)

左右の前振れの差と左旋回が続けば、`RightWorkTransfer` が実行できた仕事削減量を一往復ごとに引き継ぎます。右足を振る側の胴体ピークに余裕があるときに次の右通電を短くし、その実績が次の左半周期の時間枠に反映されます。[左右の仕事配分](../docs/SUPPORT_TRANSFER_V39.md#phase3)

左足を振る向きへ胴体が戻る途中で、足角差が一層の減速を示すときは、同じ④の `earlyLeftReleaseFloor()` が前回の右傾不足を仕事に換算します。初回補助・同じ半周期の再評価・中央での主通電が同じ時間枠を使います。[中央に戻る途中のエネルギー配分](../docs/SUPPORT_TRANSFER_V39.md#phase4)

現行の通常歩行では、④の `FootAtReturnZero` が左右それぞれで前振れ増分を測ります。`excursionTarget()` は前進・低旋回時の左1.4°、右3.6°から必要な胴体の傾きを逆算し、前回実現した傾きとの位置エネルギー差を主通電の仕事に換算します。足を振った結果と通電の対応が取れた半周期で使います。[各項の式と検証範囲](../docs/SUPPORT_TRANSFER_V39.md#phase5)

**実機での呼び出し**　[測定開始の設定](control_setup/run_settings.h)から歩行モードを選び、[experiment_runner.cpp](experiment_runner.cpp) が足・胴体の観測ごとに判断し、ホイールの通電を開始・終了します。左足の振り不足と左旋回が続けば、右足を振る半周期で左右の前振れ角の差に応じて仕事を減らします。さらに速い負方向の中央通過では、前のピークから中央までの時間と速度の二乗を必要仕事の計算に使います。正方向の中央通過に先行補助があった場合は、足姿勢とジャイロで不足仕事を再評価し、条件がそろえば前の半周期の未使用時間を使います。停止後の再始動もこの測定ループ内で扱います。[制御と10走の検証](../docs/SUPPORT_TRANSFER_V39.md#walk8-energy9)

**③の適用範囲**　通常版 `event_energy_v1` は同じ接近判定を左右に適用します。足裏の高さと胴体の減速から求める残速は推定値です。実際に荷重が移る時刻や歩幅は直接計測していません。[transfer_speed.h](walking/transfer_speed.h) にある左右別の到達履歴・経験式は旧版の比較に使えます。PCでの動画上の足縁交代後の速度推定も別に検証しています。[通常版の制御式](../docs/SUPPORT_TRANSFER_V39.md#walk8-event-energy) · [PCの3項式](../analysis/README.md#左右の移行候補の速度式を評価する)

通常版が実際に出した電流と、[予測器](support_transfer_plan.h)が比較した開始時点・幅の候補は、[歩行ログ](support_transfer_audit.cpp)で照合できます。固定脚試験などの計算は [control_trials/](control_trials/)、CADを用いる検証は [analysis/cad-shadow/](../analysis/cad-shadow/) にあります。

</details>

<details>
<summary>エネルギー・予測の計算（10件）</summary>

| ファイル | 役割 |
| --- | --- |
| [models/control_math_cache.h](models/control_math_cache.h) | 電圧・電流モデルの入力が同一のときだけ計算結果を再利用する。 |
| [models/direct_q_solver.h](models/direct_q_solver.h) | 次のピークに必要な電流の時間積分をモデルから逆算し、通電時間の候補に変換する。 |
| [models/free_peak_prediction.h](models/free_peak_prediction.h) | ゼロ通過時の角速度と直前のピーク・揺動方向から、自由揺動で届くピークの予測を補正する。 |
| [models/lateral_cg_energy.h](models/lateral_cg_energy.h) | 等価的な左右重心ずれを含む位置エネルギーと到達角を計算し、左右差の補正量を扱う。 |
| [models/lateral_energy_control.h](models/lateral_energy_control.h) | 角速度と電流の時間積分から、左右のモデル仕事と必要な入力を計算する。 |
| [models/low_peak_energy.h](models/low_peak_energy.h) | ±8°試験の正側ピークで到達エネルギーの予測誤差を追い、対象条件の通電幅を微調整する。 |
| [models/peak_error_adaptation.h](models/peak_error_adaptation.h) | 同じ側・指令条件・ホイール速度域の観測から、次ピークのエネルギー予測誤差を補正する。 |
| [models/walking_energy_loss.h](models/walking_energy_loss.h) | 自由脚で惰行した実測から、通電しない半周期に減る有効エネルギーやモデル適用範囲を見積もる。 |
| [models/wheel_work_energy_control.h](models/wheel_work_energy_control.h) | 固定脚で同定したホイール仕事と次ピークのモデルを使い、電流・パルス幅の候補を比較する。 |
| [models/work_target_policy.h](models/work_target_policy.h) | 固定脚の仕事制御用に、目標角・入力条件・開始時の入力候補やモデル適用範囲を定める。 |

</details>

<details>
<summary>開始設定（2件）</summary>

| ファイル | 役割 |
| --- | --- |
| [control_setup/foot_support_start.h](control_setup/foot_support_start.h) | 足ゼロ点・観測の有効性など、足角を必要とする測定の開始条件を画面と本体で共用する。 |
| [control_setup/run_settings.h](control_setup/run_settings.h) | 測定要求の許容値と通常歩行モードを決定し、立ち上げ時の目標角と運動の確認条件を定める。 |

</details>

<details>
<summary>設定で有効になる制御試験・補正（12件）</summary>

| ファイル | 役割 |
| --- | --- |
| [control_trials/fixed_foot/one_peak_energy_inverse.h](control_trials/fixed_foot/one_peak_energy_inverse.h) | 固定脚・負側300 mAの実測モデルで、各パルス幅の到達エネルギーを予測し、目標に近い制動時間を選ぶ。 |
| [control_trials/fixed_foot/target12_state_work.h](control_trials/fixed_foot/target12_state_work.h) | 固定脚12°の実測モデルで、電池電圧・回転数・指令候補から仕事と到達エネルギーを予測する。 |
| [control_trials/foot_balance_adaptive.h](control_trials/foot_balance_adaptive.h) | 各半周期で観測した左右足の振れ量から、歩行試験用の左右補正を調整する。 |
| [control_trials/foot_energy_balance.h](control_trials/foot_energy_balance.h) | 身体に対する左右足の角度振幅を使い、歩行試験で左右のエネルギー調整の効果を追う。 |
| [control_trials/foot_phase_cap.h](control_trials/foot_phase_cap.h) | 揺動位相に対応づけた足の振れを使い、試験時の正側通電候補に上限をかける。 |
| [control_trials/foot_span_candidate.h](control_trials/foot_span_candidate.h) | 足の角度振幅から提案された正側パルスを、元と同じ電流・エネルギーモデルで評価し直す。 |
| [control_trials/foot_span_control.h](control_trials/foot_span_control.h) | 複数周期にわたる左右足の角度振幅・左右差を集計し、試験用の入力補正を求める。 |
| [control_trials/gyro_steering.h](control_trials/gyro_steering.h) | ジャイロによる相対方位の積算と、左右の揺動目標差を用いる操舵試験の計算を定義する。 |
| [control_trials/negative_cap_recovery.h](control_trials/negative_cap_recovery.h) | 負側パルス幅の上限を条件付きで試す補正と、結果を通常の足補正の学習から外す判定。 |
| [control_trials/tilt_priority.h](control_trials/tilt_priority.h) | 起動時の傾きや左右の揺れに応じて試験中の立上げ目標・入力候補を調整する。 |
| [control_trials/walking_side_assist.h](control_trials/walking_side_assist.h) | 正側や揺れの弱い側を補助する試験用候補を、左右の足・胴体の観測から計算する。 |
| [control_trials/work_probes.h](control_trials/work_probes.h) | 仕事モデルの同定用試験で、ゼロ通過ごとに負側パルス幅・正側電流などの条件を割り当てる。 |

</details>

<details>
<summary>測定・駆動の統括、設定の保存（3件）</summary>

| ファイル | 役割 |
| --- | --- |
| [experiment_runner.cpp](experiment_runner.cpp) | 測定を進め、ピーク・ゼロ通過・足姿勢を歩行制御に渡し、通電の開始・終了と停止後の再始動を扱う。 |
| [experiment_runner.h](experiment_runner.h) | 測定状態、半周期ごとの制御状態、推定器・記録器と各制御処理の接続を定義する。 |
| [lateral_cg_store.cpp](lateral_cg_store.cpp) | 左右重心ずれの設定を本体の不揮発メモリへ保存・復元する。 |

</details>

<details>
<summary>ホイールへの指令・読出し（2件）</summary>

| ファイル | 役割 |
| --- | --- |
| [roller485_manager.cpp](roller485_manager.cpp) | I²CでRoller485へ電流・停止指令を送り、実電流・回転数・電源電圧などを読み取る。 |
| [roller485_manager.h](roller485_manager.h) | ホイールの電流指令・停止・テレメトリ読出しのインターフェース。 |

</details>

<details>
<summary>カメラ画像の取得（11件）</summary>

| ファイル | 役割 |
| --- | --- |
| [camera_capture_dma.h](camera_capture_dma.h) | センサーから画像を取り込むDMAバッファの分割長・スロット数を計算する。 |
| [camera_coexistence.cpp](camera_coexistence.cpp) | カメラの初期化、クロック、単発・連続取得、フレームの返却と停止を実装する。 |
| [camera_coexistence.h](camera_coexistence.h) | カメラの単発・連続取得を開始・停止し、状態を参照するためのインターフェース。 |
| [camera_frame_ready.h](camera_frame_ready.h) | カメラドライバーからフレームの到着、割り込み、破棄数や遅延を取得するための宣言。 |
| [camera_frame_ready_hal.c](camera_frame_ready_hal.c) | プロジェクトに保存したESP32カメラの低水準ドライバーを対応ビルドに組み込む。 |
| [camera_lifecycle.h](camera_lifecycle.h) | カメラの初期化・終了処理を指定コアに依頼し、完了結果を呼び出し側へ返す。 |
| [camera_row_overlap.cpp](camera_row_overlap.cpp) | 受信済みの画像上段・下段を先に取り出し、フレーム受信中にマーカー認識の前処理を進める。 |
| [camera_row_overlap.h](camera_row_overlap.h) | カメラドライバーと足認識側の間で、部分画像と前処理済みデータを受け渡す。 |
| [camera_sensor_profile.h](camera_sensor_profile.h) | GC0308の読出しタイミングや行の間引きなど、ビルドごとの撮像設定を定める。 |
| [camera_task_priority_patch.cpp](camera_task_priority_patch.cpp) | カメラの内部タスクを作る際、使用コア・優先度・スタックを実機向け設定に調整する。 |
| [camera_task_priority_patch.h](camera_task_priority_patch.h) | カメラ内部タスクの設定・スタック使用状況を確認するインターフェース。 |

</details>

<details>
<summary>足マーカー認識・足角推定（16件）</summary>

| ファイル | 役割 |
| --- | --- |
| [foot_angle_estimator.cpp](foot_angle_estimator.cpp) | 左右の白マーカーの横位置を校正表とゼロ位置に照らし、胴体基準の足角に変換する。 |
| [foot_angle_estimator.h](foot_angle_estimator.h) | 足角の値・有効性・換算係数を表す結果型と推定処理のインターフェース。 |
| [foot_calibration.h](foot_calibration.h) | 左右足の画像位置と角度の対応表、範囲外の扱い、ゼロ点を確定する条件をまとめる。 |
| [foot_calibration_diagnostics.h](foot_calibration_diagnostics.h) | 足角の校正表と判定範囲を、Web診断・画像情報・ログ用JSONに出力する。 |
| [foot_fast_policy.h](foot_fast_policy.h) | 画像取得・認識の処理量や足観測の保存量を制限し、遅延の分布を記録する。 |
| [foot_image_rows.h](foot_image_rows.h) | 撮像時の行配置を認識用の画像座標に対応させ、上段・下段の必要な行を保持する。 |
| [foot_motion_prediction.h](foot_motion_prediction.h) | 遅れて届く足角の履歴から、現在の姿勢と前振り・折り返し・戻りの位相を予測する。 |
| [foot_observer.cpp](foot_observer.cpp) | 画像取得から左右マーカー追跡・足角算出までを実行し、観測時刻・有効性と一緒に公開する。 |
| [foot_observer.h](foot_observer.h) | 足画像の観測レコード、左右足の状態、プレビューとカメラタスクのインターフェース。 |
| [foot_tracking_config.h](foot_tracking_config.h) | 足マーカーを探す画像領域と品質判定しきい値、左右の足角の座標規約を定める。 |
| [marker_identity_policy.h](marker_identity_policy.h) | 白マーカー候補が大きく移動して品質も落ちたとき、同じマーカーとみなすか判定する。 |
| [periodic_foot_state.h](periodic_foot_state.h) | 左右足の実測履歴から定周期時刻の角度を算出し、保持・短時間外挿・欠測を区別する。 |
| [periodic_foot_stream.cpp](periodic_foot_stream.cpp) | 足観測を受け、25 ms周期で左右足の角度・出典時刻・品質を発行する。 |
| [periodic_foot_stream.h](periodic_foot_stream.h) | 制御ループで定周期の足角を発行し、最新値と記録用の列を読み出すための宣言。 |
| [white_marker_tracker.cpp](white_marker_tracker.cpp) | 必要な画像行から白いマーカー候補を探し、位置・形状・コントラスト・追跡履歴で左右足の観測を選ぶ。 |
| [white_marker_tracker.h](white_marker_tracker.h) | 白マーカーの位置・品質・欠測理由、候補追跡と画像前処理に使う型とインターフェース。 |

</details>

<details>
<summary>IMU・胴体姿勢推定（16件）</summary>

| ファイル | 役割 |
| --- | --- |
| [beta_phase_controller.h](beta_phase_controller.h) | 比較用の姿勢推定で、通電後の角速度・切り返しに応じてフィルターのβを切り替える。 |
| [bmi270_timing_reader.h](bmi270_timing_reader.h) | BMI270の更新状態を確認し、必要な加速度・ジャイロのレジスタを読み、時刻を付ける。 |
| [imu_acquisition_audit.h](imu_acquisition_audit.h) | 測定開始境界でのIMU連番・取りこぼしや、センサー読出し時間の統計を記録する。 |
| [imu_i2c_transport.cpp](imu_i2c_transport.cpp) | BMI270専用のI²Cバスを初期化し、割り込みを使うドライバーでレジスタを読む。 |
| [imu_i2c_transport.h](imu_i2c_transport.h) | BMI270用のI²Cドライバーを初期化し、準備状態を確認して読み取るための宣言。 |
| [imu_manager.cpp](imu_manager.cpp) | IMUを初期化し、専用タスクで加速度・ジャイロを取得して時刻・連番付きで制御に渡す。 |
| [imu_manager.h](imu_manager.h) | IMU読出し結果の形式、センサー取得タスク、制御側が最新データを読むための宣言。 |
| [imu_poll_timer.h](imu_poll_timer.h) | ハードウェアタイマーでIMUの読出しタスクを定周期に起こす。 |
| [madgwick_pitch.h](madgwick_pitch.h) | 比較用Madgwickフィルターのクォータニオンから必要なピッチ角だけを取り出す。 |
| [mekf6.cpp](mekf6.cpp) | ジャイロで姿勢を予測し、加速度で補正する乗法型拡張カルマンフィルターを実装する。 |
| [mekf6.hpp](mekf6.hpp) | 姿勢クォータニオン、ジャイロバイアス、MEKFの設定・状態・演算インターフェース。 |
| [mekf_attitude_diagnostics.cpp](mekf_attitude_diagnostics.cpp) | MEKFの姿勢・バイアスなどを制御側で診断用のスナップショットに複製する。 |
| [mekf_attitude_diagnostics.h](mekf_attitude_diagnostics.h) | コピーしたMEKF状態の形式と、Webで確認する姿勢診断JSONの生成を定義する。 |
| [upright_pose_guide.h](upright_pose_guide.h) | 加速度で見た直立の目安と、起動時の機体の立て方を知らせるLEDタイミングを定める。 |
| [upright_reference.h](upright_reference.h) | 明示的な直立姿勢の取得、記録値の妥当性確認、保存基準を用いた相対角の計算を定義する。 |
| [upright_reference_store.cpp](upright_reference_store.cpp) | 直立姿勢として保存した基準を本体の不揮発メモリに読み書きする。 |

</details>

<details>
<summary>歩容の観測・支持移行候補の比較（8件）</summary>

| ファイル | 役割 |
| --- | --- |
| [foot_phase_observer.h](foot_phase_observer.h) | 胴体ピークと足の画像時刻を対応づけ、半周期・一往復での足角の変化量を集計する。 |
| [gait_turn_observer.h](gait_turn_observer.h) | 同じ揺動位相で左右足の振れと胴体方位の変化を比べ、旋回の傾向を判定する。 |
| [gait_turn_run.cpp](gait_turn_run.cpp) | 胴体ピークごとに旋回観測を集計し、完了した周期の結果をログ用JSONへ書き出す。 |
| [gait_turn_run.h](gait_turn_run.h) | 歩行中に旋回観測・足フレームを受け取り、周期単位で結果を保持するインターフェース。 |
| [gyro_heading_diagnostic.cpp](gyro_heading_diagnostic.cpp) | ジャイロのバイアスと軸向きを補正し、独立した胴体方位の診断値を更新する。 |
| [support_transfer_audit.cpp](support_transfer_audit.cpp) | 制御状態を別タスクで読み、支持移行の入力候補と結果を比較用に計算・記録する。 |
| [support_transfer_audit.h](support_transfer_audit.h) | 比較用の支持移行計算へ渡す状態と、実際のモータ指令から独立した記録処理を定義する。 |
| [support_transfer_plan.h](support_transfer_plan.h) | 共通の接地幾何と支持移行モデルを使い、開始時点と通電幅の候補を比較・記録するための予測器。 |

</details>

<details>
<summary>Wi-Fi・Web通信・ログ転送（11件）</summary>

| ファイル | 役割 |
| --- | --- |
| [bounded_web_server.cpp](bounded_web_server.cpp) | 大きなページなどのHTTP応答を小分けに書き、送信の停滞や未完了を検出する。 |
| [bounded_web_server.h](bounded_web_server.h) | 送信量を制限するHTTPサーバーと、完了・未完了・停滞を報告するインターフェース。 |
| [export_gzip.h](export_gzip.h) | RWLOGの転送パケットをgzipにまとめ、転送量を減らせる場合に圧縮応答を生成する。 |
| [export_protocol.h](export_protocol.h) | RWLOG転送の範囲、パケット長、CRC、複数の記録領域からのコピーを扱う。 |
| [export_transport_recovery.h](export_transport_recovery.h) | ログ取得の進捗と通信停止時間を追跡し、HTTP待受けやWi-Fiを復旧する条件を判定する。 |
| [immutable_export.cpp](immutable_export.cpp) | 停止後のRWLOGを確定し、同じ内容を位置指定で繰り返し読めるようにする。転送時の圧縮も受け持つ。 |
| [immutable_export.h](immutable_export.h) | 確定済みログの状態、識別トークン、範囲読出し、転送用タスクのインターフェース。 |
| [offline_run_session.h](offline_run_session.h) | Webの開始要求から測定中・終了後の復帰まで、HTTP処理と測定の状態遷移を管理する。 |
| [runtime_page_encoding.h](runtime_page_encoding.h) | ブラウザーのAccept-Encodingを読み、測定ページをgzipまたは無圧縮で返せるか判定する。 |
| [web_ui.cpp](web_ui.cpp) | 機体のHTTPルートを実装し、状態表示、測定開始、カメラ診断、RWLOG取得・再開を処理する。 |
| [web_ui.h](web_ui.h) | 測定ページ、機体状態、ログ転送と復旧を管理するWebサーバー側の状態と操作を宣言する。 |

</details>

<details>
<summary>測定ログの記録・符号化（11件）</summary>

| ファイル | 役割 |
| --- | --- |
| [compact_json_table.h](compact_json_table.h) | ログ確定時に、各レコードの項目名と値を表形式のJSONに書き出す。 |
| [log_quantization.cpp](log_quantization.cpp) | ログ用の浮動小数点値を、決められた丸め方と上限・下限で整数に符号化する。 |
| [log_quantization.h](log_quantization.h) | RWLOG各項目に用いるスケーリング・飽和つき整数変換のインターフェース。 |
| [log_sample_encoder.cpp](log_sample_encoder.cpp) | 同時点の制御状態とホイールの読み値を、RWLOGの1サンプルに符号化する。 |
| [log_sample_encoder.h](log_sample_encoder.h) | 制御・ホイールのスナップショットを所定のログ行に変換する宣言。 |
| [log_types.h](log_types.h) | RWLOGのファイルヘッダー、サンプル行や各種記録のバイナリ形式を定義する。 |
| [psram_archive.h](psram_archive.h) | 診断レコード用の配列を起動時にPSRAMへ確保し、測定中の動的確保を避ける。 |
| [psram_logger.cpp](psram_logger.cpp) | 測定サンプルとイベントをPSRAMに記録し、足観測などの記録を含むRWLOGのメタデータを停止後に組み立てる。 |
| [psram_logger.h](psram_logger.h) | 測定・イベントの記録形式と、記録の開始・追記・読出しのインターフェース。 |
| [psram_string.h](psram_string.h) | 大きなログメタデータ用にPSRAM上で文字列を組み立て、容量不足を検出する。 |
| [solver_audit.h](solver_audit.h) | 制御計算の入力・候補・決定値を記録し、測定終了後の比較に使う。 |

</details>

<details>
<summary>実行管理・設定・稼働診断（13件）</summary>

| ファイル | 役割 |
| --- | --- |
| [config.h](config.h) | 基板、センサー周期、制御条件、計測時間、同期LEDなどの共通設定を集める。 |
| [control_latency.cpp](control_latency.cpp) | IMUの読出しから制御側での受領・処理までの所要時間を計測し集計する。 |
| [control_latency.h](control_latency.h) | 制御側への到着遅延、I/O区間、進行回数を記録する型と測定点を定める。 |
| [control_work_profile.cpp](control_work_profile.cpp) | 制御タスク内の処理別の所要時間を診断JSONにまとめる。 |
| [control_work_profile.h](control_work_profile.h) | 制御タスク内を段階に分け、通電中・それ以外の時間統計を収集する。 |
| [diagnostic_journal.h](diagnostic_journal.h) | 再起動をまたぐRTC診断記録、スタック検査の頻度、USB診断の制御を扱う。 |
| [experiment_status.h](experiment_status.h) | 姿勢・角速度、測定状態、制御指令などを共有・表示・記録する状態データを定義する。 |
| [main.cpp](main.cpp) | 起動時に機体とタスクを初期化し、足・姿勢・歩行制御・ログ・Webを接続する。 |
| [realtime_code.h](realtime_code.h) | 時間制約の厳しい関数に適用する内部RAM配置やコンパイラ最適化の指定をまとめる。 |
| [run_control_worker.h](run_control_worker.h) | Webから受けた開始・クリア・校正などの要求を制御側に渡し、画面が読める状態コピーを作る。 |
| [runtime_diagnostics.cpp](runtime_diagnostics.cpp) | 起動段階、停止箇所、タスクの生存と空きメモリを記録し、USBなどから診断できるようにする。 |
| [runtime_diagnostics.h](runtime_diagnostics.h) | 制御・IMU・カメラ・HTTP・ホイール・転送の各診断項目と記録用の呼び出しを定義する。 |
| [timing_deadline.h](timing_deadline.h) | 処理時間が設定予算を超えた回数などを、制御を妨げにくい整数カウンタで記録する。 |

</details>

<details>
<summary>本体ソースの案内（1件）</summary>

| ファイル | 役割 |
| --- | --- |
| [README.md](README.md) | 通常歩行の入口、実通電の経路、比較記録とCAD検証の場所を案内する。 |

</details>
