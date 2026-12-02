# 実測データと歩行制御の研究

新しい試行を受け取ったら、[歩行シミュレータ](simulator/simulate.py) で胴体・足の応答を評価し、[walk7の入力再生](simulator/replay_walk7.py) で同じ観測から実機の判定を再現できる。ここで比較できる範囲は、新しい入力を最初に選ぶ時点までの実測軌道に限られる。入力を変えた後の歩幅・進行方向は別の実測で確認する。

## エネルギー制御と画像からの3D復元を再現する

胴体が左右それぞれ8°に達する歩行の歩幅は、提供された組立CAD、受動脚、平らな床から計算できます。`analysis/simulator/roll_stride_physics.py --sweep` は足角ログを入力に使わず、胴体の傾き・揺れの周期・床の摩擦を変えて、足の前振れと床上の一歩を個別に求めます。実機の胴体波形と動画を使った検証も同じPCプログラムで再現できます。[胴体8°と歩幅の物理モデル・再現手順](../docs/SUPPORT_TRANSFER_V39.md#body-eight-stride)

左右の前振れがそろって出た低旋回区間、足を振るために必要な胴体の傾き、通常の中央通過で選ぶ通電幅とそれに対する胴体の応答を再計算できます。足の式の学習・検証は試行単位で分け、通電幅の再生は機体に組み込むC++の計算を呼び出します。[phase5の測定条件・係数・再現手順](../docs/SUPPORT_TRANSFER_V39.md#phase5)

- `analysis/simulator/foot_release_phase.py --paired-stride` で左右の胴体ピーク・前振れ・ジャイロ旋回を照合する。
- `analysis/simulator/placement_replay.py --stride-work` で、撮影・受信時刻と実際に終了した通電を対応付けながら、左右一続きの時間枠で新しい主通電の幅を再生する。
- `analysis/simulator/contact_work_replay.py --stride-response` で、その幅を使い、支持移行で手前の運動変化をどれだけ引き継ぐかに応じて左右の傾きと滞在時間がどう変わるかを調べる。

左足を振る前に足角から減速を予測できる範囲は、`python -B analysis/simulator/foot_phase_check.py analysis/local --passive-loss` で過去9走と直近2走に分けて検証できる。[phase4の式、通電幅、局所モデルの限界](../docs/SUPPORT_TRANSFER_V39.md#phase4)

左右の足の出方の差が続いたとき、右足を振る側に使う仕事を減らすと次の左へどれだけ通電を回せるかは、`placement_replay.py --right-transfer` で照合できる。入力はphase3より前の展開済みRWLOG。[9走の再現コマンドと、床上の歩幅・旋回を評価する区間](../docs/SUPPORT_TRANSFER_V39.md#phase3)

11月30日の2走について、過去6走から求めた予測式を計4走で検証した。通常の負方向ZEROから次の胴体ピークを予測する計算、左足の振れが正ピークまで続く条件、実測電流を早めた場合の仕事の比較を再実行できる。[energy9の検証と実行コマンド](../docs/SUPPORT_TRANSFER_V39.md#walk8-energy9)

11月29日の測定 `79914972` と `196563077` は、元のRWLOGをそれぞれ `analysis/local/<試行>/decoded` に展開して次の順に実行する。動画は元の名前のままPCの「カメラ ロール」に置く。最初の2つのスクリプトは `--videos` と `--cad` で保存先を指定できる。出力はローカルに保存する。[結果と解釈](../docs/SUPPORT_TRANSFER_V39.md#walk8-energy3)

```powershell
$out = "analysis/local/20261129-ground"
python -B analysis/measurement/measure_ground_contact.py
python -B analysis/measurement/recover_floor_body_pose.py
python -B analysis/simulator/replay_walk7.py --bilateral --after-first analysis/local/79914972/decoded analysis/local/196563077/decoded | Set-Content -Encoding utf8 "$out/recheck.jsonl"
python -B analysis/simulator/contact_work_replay.py --ground "$out/ground-summary.json" --body "analysis/local/20261129-body3d/body-summary.json" --rechecks "$out/recheck.jsonl" --output "$out/simulation.json" --plot "$out/energy-and-turning.png"
python -B analysis/simulator/steering_work_audit.py --local analysis/local --output "$out/steering-work.json"
```

最後の旋回検証には `64352791`、`72996579`、`105712643`、`302756926` の同じ形式の展開ログも使う。

歩行器の入力に採用した式、実測の誤差、PCで比較した早期通電を[walk8-energy2の検証](../docs/SUPPORT_TRANSFER_V39.md#walk8-energy2)にまとめた。通常ZEROから次のピークまでは36試行、支持移行前の判定には当時受領済みの足角が得られる試行を使う。次のコマンドは研究PCの元のRWLOGからCRCを再確認して再生する。PythonにNumPy、図と写真の計測にはOpenCVとMatplotlibが必要。

```powershell
$raw = "$env:USERPROFILE/Downloads"
python -B analysis/simulator/optimize_zero_work.py $raw --chains --output analysis/local/energy-policy/zero-chain.json
python -B analysis/simulator/approach_energy.py --raw-dir $raw --output analysis/local/early-energy/rebuilt --bootstrap 1000
```

3D復元には、試行105712643と302756926それぞれの `analysis/local/<試行>/sync/source=dv.mp4`、同フォルダーの一つ上の `shared-video.mp4`、`decoded/` の展開ログを使う。胴体4点の座標は組立GLBから取り出す。`--cad` でファイルを指定できる。足板の推論環境を作る手順は[MASt3Rの実行環境](mast3r/README.md)にある。

```powershell
python -B analysis/measurement/verify_video_body_motion.py --data analysis/local --output analysis/local/visual-energy-20261129
python -B analysis/mast3r/validate_walking_clips.py --data analysis/local --output analysis/local/reproduced-foot --runtime analysis/local/mast3r-runtime
python -B analysis/simulator/transfer_rollout.py --raw-dir $raw --plans analysis/local/early-energy/rebuilt/events.csv --video-windows analysis/local/visual-energy-20261129/camera-event-windows.csv --out analysis/local/energy-policy/rollout.json --plot analysis/local/energy-policy/rollout.png
python -B analysis/measurement/verify_terminal_video.py --video-64352791 "$env:USERPROFILE/Pictures/Camera Roll/WIN_20261127_19_21_36_Pro.mp4" --video-72996579 analysis/local/72996579/shared-video.mp4 --output analysis/local/visual-energy-20261129
```

短期シミュレータは11/25の6試行で胴体の運動を同定し、11/27の4試行を評価に使う。角速度を一定と置く場合、足角を固定して胴体を積分する場合、足角も伝播させる場合を比較する。支持判定を前倒しした場合は、元の通電と同じ幅を遅らせた場合とを同じ初期状態から積分する。実行されなかった入力の図はモデル予測である。停止時の動画追跡は、LED同期の幅と射影が許す範囲で折り返しの有無を検証する。

## 新しいRWLOGを評価する

リポジトリのルートから実行する。シミュレータはPython 3とNumPyを使う。実機と同じC++の判定を再生するには `g++` もPATHに必要。

```powershell
$raw = "$env:USERPROFILE/Downloads"
$trial = "$raw/energy_control_autonomous_run_1_44453706.rwlog"
python -B analysis/simulator/simulate.py --raw-dir $raw --evaluate-run $trial --json-out analysis/local/evaluation.json
python -B analysis/simulator/replay_walk7.py --after-first --event-allocation $trial
```

最初のPythonコマンドでは `--raw-dir` から参照8走（69501075、224021399、69728952、205922296、50784949、52400264、45820669、239670034）を読み、評価用の試行を別に指定する。CRC検査と展開は一時ディレクトリで行う。続く入力再生には指定したRWLOGだけを使う。対象は必要な電流・姿勢・足の時系列を保存した版。全体の再現には上記8走と33125639、216664125を使う。`--part floor` は同梱した床上の計測表だけで実行できる。[シミュレータの評価方法・モデルの仮定](https://github.com/temesotejam/rw-walker-motion-control/blob/481a221e22352d8744a6accf8d1ce4670b6e9bcc/analysis/2026-11-22-walking-simulator/README.md) · [walk7再生の実測結果](https://github.com/temesotejam/rw-walker-motion-control/blob/481a221e22352d8744a6accf8d1ce4670b6e9bcc/analysis/2026-11-25-walk6-replay/README.md)

## 調べたい現象から選ぶ

| 見たいもの | 入口 |
|---|---|
| 動画で次の足が着く前と旧支持足が離れた後の胴体角速度 | [撮影とLED同期の手順](../docs/SUPPORT_TRANSFER_V39.md#動画とrwlogで支持が移る前後の角速度を測る)、[左右別の測定](measurement/measure_transfer_speeds.py) |
| 撮影済みの動画から見える形状と左右足の動き | [MASt3Rの実行環境](mast3r/)、[実測角でCADを動かす手順](#動画に合わせたcad再生) |
| 足縁が交代した後に残る胴体角速度を、入口の姿勢から予測できるか | [左右の移行候補の速度式を評価する](#左右の移行候補の速度式を評価する) |
| 支持移行に向けた通電の開始・幅と、実測された到達点 | [予測器の再生](support/replay_support_transfer.py)、[実測の採点](support/score_observed_transfers.py)、[操作手順](../docs/SUPPORT_TRANSFER_V39.md) |
| 足の出方・戻り方と半周期の不足仕事 | [イベントごとのエネルギー再生](support/replay_event_foot_energy.py) |
| 画像取得、足角度の計算・発行、制御への到着 | [歩行中の足角度計測](measurement/audit_walking_foot_measurements.py)、[時刻の内訳](measurement/analyze_foot_latency.py) |
| 実測ログ上での定周期足角度 | [定周期推定器の再生](measurement/replay_periodic_foot.py) |
| 足を振ったときの足裏形状とエネルギー的な中立点 | [中立点の計算](measurement/analyze_energy_neutral_v14.py)、[CADの診断実装](cad-shadow/)、[形状・重心の仮定](../docs/ENERGY_NEUTRAL_V14.md) |

## 過去の試行を再現する

整理時点でGitに保存していた試行別の解析コード、図表、CSV、旧版の再現手順は日付ごとに確認できる。[過去の研究一覧](https://github.com/temesotejam/rw-walker-motion-control/tree/481a221e22352d8744a6accf8d1ce4670b6e9bcc/analysis) · [試行44453706と38871004の図](https://github.com/temesotejam/rw-walker-motion-control/tree/481a221e22352d8744a6accf8d1ce4670b6e9bcc/analysis/2026-11-25-walk6-logfix1-trial)

このPCの整理前コピーは `C:\Users\arika\Desktop\walker-backups\rw-walker-motion-control_20261127_before_project_cleanup_481a221\project` にある。Git管理外で旧作業ツリーに展開していたデータもコピーしてある。元のRWLOGと動画は提供時の場所にあり、新しい変換結果や図は `analysis/local/` に保存できる。

## ファイル別の役割

実測の再生、支持移行の評価、足角の精度・遅延、CAD形状の照合に用いるファイルを挙げます。

<details>
<summary>研究の案内（1件）</summary>

| ファイル | 役割 |
| --- | --- |
| [README.md](README.md) | 実測ログの展開後に実行する研究プログラムと、旧試行の保管場所を案内する。 |

</details>

<details>
<summary>実測に基づくシミュレーション（35件）</summary>

| ファイル | 役割 |
| --- | --- |
| [simulator/action_model.py](simulator/action_model.py) | ログから角速度の変化を学習し、正側ピークから中心へ戻る区間で別の電流入力を試算する。 |
| [simulator/approach_energy.py](simulator/approach_energy.py) | 足姿勢と運動エネルギーから早期通電の利得を調べ、別試行・別日・試行単位再標本化で確認する。 |
| [simulator/optimize_zero_work.py](simulator/optimize_zero_work.py) | エネルギー収支に対する通常ZEROの仕事補正を選び、単発と連続3半周期で予測する。 |
| [simulator/transfer_rollout.py](simulator/transfer_rollout.py) | 早期通電を同じ初期状態から5 ms刻みで積分し、実際の指令の再生と外部映像に照合する。 |
| [simulator/add_early_watch.py](simulator/add_early_watch.py) | 中心へ戻る途中に早めの監視角を加えた場合の検出・見逃しを比較する。 |
| [simulator/aid_current_delivery.py](simulator/aid_current_delivery.py) | 左向きの補助入力で、中心通過または折り返しまでに届いた電流を積分する。 |
| [simulator/arrival_calibration.cpp](simulator/arrival_calibration.cpp) | 右へ揺れる際の到達エネルギーと入力選択の本体コードをPCから呼び出す。 |
| [simulator/arrival_calibration.py](simulator/arrival_calibration.py) | 過去の中心通過と到達点にモデルを合わせ、右向き入力の本体判定を再生する。 |
| [simulator/foot_release_phase.py](simulator/foot_release_phase.py) | 左足が胴体の正ピークまで前に残ったか、揺れの速度・滞在時間・左右の足裏高さ差を走行単位で照合する。 |
| [simulator/foot_placement.py](simulator/foot_placement.py) | 各足が次の中央通過まで保つ角度を推定し、別の実測で予測誤差・補正方向・位相別の方位変化を検証する。[足角の再現手順](../docs/SUPPORT_TRANSFER_V39.md#foot-placement) · [足だけによる旋回判定・検証](../docs/SUPPORT_TRANSFER_V39.md#yaw-energy) |
| [simulator/placement_replay.py](simulator/placement_replay.py) | `--left-arrival` で同側の実測ピークから左の仕事配分を再計算し、次の右の通電枠も評価する。`--peak-forecasts` は胴体ピークの予測誤差、`--match-work` は同じ走行内で条件をそろえた半周期の仕事差と実測足角差を出す。[再現コマンドと結果](../docs/SUPPORT_TRANSFER_V39.md#phase2) |
| [simulator/foot_work_balance.py](simulator/foot_work_balance.py) | 左右の足角差を仕事差に変換し、左右の通電指令で実際に移せる仕事量を調べる。 |
| [simulator/positive_phase_work.py](simulator/positive_phase_work.py) | 実測電流の波形を同じ電荷で早めた場合、左足を振る半周期で胴体に加える仕事がどれだけ変わるか求める。 |
| [simulator/floor_check.py](simulator/floor_check.py) | 中心通過から次のピークまでに足が床基準でどの程度動いたかを計測表で比較する。 |
| [simulator/floor_observations.csv](simulator/floor_observations.csv) | 動画から得た左右の足の前進量と横移動量を床の格子単位で保持する。 |
| [simulator/floor_video.py](simulator/floor_video.py) | 床格子に合わせた動画から左右の足を追跡し、画面座標を床座標へ写す。 |
| [simulator/foot_kinematics.py](simulator/foot_kinematics.py) | 定周期足角の観測履歴から、判断時点で分かる左右の足角・角速度を取り出す。 |
| [simulator/foot_phase_check.py](simulator/foot_phase_check.py) | 両足の角速度を加えたときに中心への到達予測が改善するかを調べる。 |
| [simulator/legacy_check.py](simulator/legacy_check.py) | 旧v14の2試行を、受領時刻・校正・符号が確認できる範囲で新しい基準と比較する。 |
| [simulator/loss_observer.py](simulator/loss_observer.py) | IMUで観測した減速を使う損失補正を、補助後と惰性で戻る区間で再生する。 |
| [simulator/peak_mpc.h](simulator/peak_mpc.h) | 過去9走で同定した通電幅と次ピーク・角速度・回転数のモデルを、PCで過去の制御候補と比較するために保管する。 |
| [simulator/phase_dynamics.py](simulator/phase_dynamics.py) | 足・胴体・エネルギーの情報から左向きの戻り軌道を予測し、試行を分けて実測と比較する。 |
| [simulator/post_zero_carry.py](simulator/post_zero_carry.py) | 実際に中心を通過した後、受け側足裏の円弧に届くまでの運動を再生する。 |
| [simulator/receiving_carry.py](simulator/receiving_carry.py) | 左向きの入力判断と受け側足裏の到達候補を、その後の実測運動と対応付ける。 |
| [simulator/replay_walk7.py](simulator/replay_walk7.py) | 保存した実測軌道にwalk7などの補助・再始動判定を適用し、最初に判断が変わる点を調べる。 |
| [simulator/return_history_replay.py](simulator/return_history_replay.py) | 当時までの履歴を使い、左向きの補助入力の再判断を測定と同じ時点で再生する。 |
| [simulator/return_history_selector.cpp](simulator/return_history_selector.cpp) | 戻り履歴、仕事から通電時間への逆算、ホイール制限の本体実装をPCで呼ぶ。 |
| [simulator/return_model.py](simulator/return_model.py) | 正側ピークから惰性で戻る実測例から、中心に届くか途中で折り返すかを予測する。 |
| [simulator/right_candidates.py](simulator/right_candidates.py) | 右向きの中心通過で選ぶ通電幅を、過去に近い条件で実行した例と比較する。 |
| [simulator/simulate.py](simulator/simulate.py) | 基準走行を読み込み、各モデルの再生や新しいRWLOGの評価をまとめて実行する。 |
| [simulator/startup_direction.py](simulator/startup_direction.py) | 最初のホイール電流を反転した場合の胴体の動きと、折り返しの認識を再生する。[実測との比較・再現手順](../docs/SUPPORT_TRANSFER_V39.md#reverse-start) |
| [simulator/startup_turn.py](simulator/startup_turn.py) | 逆始動後の足振幅差を周期ごとに予測し、同じ側へ曲がる条件と逆へ曲がる条件を比較する。[検証方法と結果](../docs/SUPPORT_TRANSFER_V39.md#startup-turn-simulation) |
| [simulator/walk7_detectors.cpp](simulator/walk7_detectors.cpp) | walk7の本体側観測判定を、実測データでPC上から動かす。 |
| [simulator/contact_work_replay.py](simulator/contact_work_replay.py) | 床上の実測軌道で入力を変更し、中央への到達、床で失う仕事、電流・開始時点への感度を求める。 |
| [simulator/steering_work_audit.py](simulator/steering_work_audit.py) | 6試行について左右の仕事配分と次周期の振り幅差を検証し、再配分できる実入力を数える。 |

</details>

<details>
<summary>支持移行とエネルギーの再生（7件）</summary>

| ファイル | 役割 |
| --- | --- |
| [support/event_foot_energy_candidate.py](support/event_foot_energy_candidate.py) | 中心への到達に必要な仕事と反対側ピークへ向けた仕事を比較し、入力候補を試算する。 |
| [support/event_foot_features.py](support/event_foot_features.py) | 入力イベント時点までに制御側が受領した足角から、足の出方・戻り方を復元する。 |
| [support/event_foot_outcomes.py](support/event_foot_outcomes.py) | 補助入力の判断を、同じ半周期内で起きた中心通過やピークに対応付ける。 |
| [support/replay_event_foot_energy.py](support/replay_event_foot_energy.py) | v37の実測ログで、足角を使う補助入力候補と当時の判断を比較する。 |
| [support/replay_support_transfer.py](support/replay_support_transfer.py) | イベント単位の支持移行計画を実測ログで再生し、幾何学的な到達目安と比較する。 |
| [support/score_observed_transfers.py](support/score_observed_transfers.py) | 支持移行予測と、動画の注釈または実測の胴体運動を照合する。 |
| [support/support_transfer_replay.cpp](support/support_transfer_replay.cpp) | 本体の定周期足角推定と支持移行の計画計算をPCで呼び出す。 |

</details>

<details>
<summary>足角・計測の分析（14件）</summary>

| ファイル | 役割 |
| --- | --- |
| [measurement/analyze_energy_neutral_v14.py](measurement/analyze_energy_neutral_v14.py) | 足角を固定して重心高さの谷と左右の接触が切り替わる角度を比較する。 |
| [measurement/verify_video_body_motion.py](measurement/verify_video_body_motion.py) | CADの実寸4点で動画の胴体位置を復元し、LEDとIMUで検証する。 |
| [measurement/score_startup_direction.py](measurement/score_startup_direction.py) | 通常・逆始動のRWLOGから、最初の指令と折り返し、3～6周期の左右の足振幅差と旋回を同じ区間で比較する。[実験手順](../docs/SUPPORT_TRANSFER_V39.md#startup-direction-field-trial) |
| [measurement/measure_ground_contact.py](measurement/measure_ground_contact.py) | 床の方眼を較正し、足板の向き・右足縁の床に対する位置と静止時の検出誤差を測定する。 |
| [measurement/recover_floor_body_pose.py](measurement/recover_floor_body_pose.py) | 床とCADの固定点を使って胴体位置と向きを復元し、画像単独の姿勢推定と照合する。 |
| [measurement/replay_flat_floor_contact.py](measurement/replay_flat_floor_contact.py) | 共通の床で両足裏が貫通しないように三次元軌跡を復元し、旋回中の足の動きを動画と照合する。 |
| [measurement/video_validation_inputs.json](measurement/video_validation_inputs.json) | 再現に使う動画のフレーム、LED時計の範囲、足縁の注釈を保存する。 |
| [measurement/verify_terminal_video.py](measurement/verify_terminal_video.py) | 自立停止した2試行で補助通電の直前・直後の胴体を追跡する。 |
| [measurement/analyze_foot_latency.py](measurement/analyze_foot_latency.py) | ログにあるカメラの取得・処理・制御受領の時刻から各段階の遅れを集計する。 |
| [measurement/audit_walking_foot_measurements.py](measurement/audit_walking_foot_measurements.py) | 歩行中の足角の有効率、欠測間隔や観測時刻を実測ログで調べる。 |
| [measurement/replay_periodic_foot.py](measurement/replay_periodic_foot.py) | 過去の足角が制御側に届いた時刻に合わせて定周期推定器を再生する。 |
| [measurement/measure_transfer_speeds.py](measurement/measure_transfer_speeds.py) | 動画のLEDとRWLOGを同期し、観察した接地・離地の区間前後で胴体角速度、進入時の左右足角、通電状況を取り出す。 |
| [measurement/replay_video_pose.py](measurement/replay_video_pose.py) | 動画と同じ時刻の左右足角・胴体姿勢を使って機体のCADを正面から再生する。 |
| [measurement/replay_rate_windows.py](measurement/replay_rate_windows.py) | 通常の固定線形式で、次の支持足へ向かう胴体角速度を求める。 |
| [measurement/fit_transfer_proxy.py](measurement/fit_transfer_proxy.py) | 動画の足縁交代とログを同期し、学習・検証に使う実測表を作る。以前の回帰式も再現できる。 |

</details>

<details>
<summary>CAD形状による比較（5件）</summary>

| ファイル | 役割 |
| --- | --- |
| [cad-shadow/README.md](cad-shadow/README.md) | CAD診断で使う座標・角度の仮定と、照合できる範囲を記す。 |
| [cad-shadow/cad_support.h](cad-shadow/cad_support.h) | CAD足裏頂点から左右の最低高さと支持の切り替わり候補を求める。 |
| [cad-shadow/cad_support_vertices.h](cad-shadow/cad_support_vertices.h) | 提供CADから抽出した左右足裏の頂点座標を保持する。 |
| [cad-shadow/foot_pose_prediction.h](cad-shadow/foot_pose_prediction.h) | 足の連続観測からCAD診断に渡す前振れ角を予測する。 |
| [cad-shadow/generate_cad_support.py](cad-shadow/generate_cad_support.py) | 機体のGLBファイルから足裏頂点ヘッダーを再生成する。 |

</details>

## 動画に合わせたCAD再生

RWLOGを `tools/convert_rwlog_to_csv.py` で展開し、LEDから求めた測定開始の動画時刻を渡す。PythonにはNumPy、OpenCV、Matplotlibが必要。次は試行72996579での近似同期の例。開始時刻は動画ごとに測る。

```powershell
python analysis/measurement/replay_video_pose.py --video clip.mp4 --decoded analysis/local/trial/decoded --cad rw_walker_uploaded_assembly.glb --video-zero-s 6.84 --output analysis/local/trial/replay.mp4
```

複数のLED時刻から時計のずれを求めた場合は `--video-zero-s` の代わりに `--clock clock.json` を渡す。形式は `[有効区間開始ms, 有効区間終了ms, [[傾き, 切片ms], ...]]`。計測時刻は「傾き × 動画時刻 + 切片」で求める。CADでは機体中心を固定し、胴体の左右・前後傾斜と脚の振りを再生する。足裏高さは水平な床とCADの円弧から計算する。撮影時刻で足角を補間できないフレームは欠測として表示する。床上移動・ヨー・鉛直荷重の推定には別途測定が必要。

[MASt3Rの解析フォルダー](mast3r/)には環境作成、動画ペアの推論、依存リスト、実行案内、[歩行動画の2解像度での再現・採点](mast3r/validate_walking_clips.py)がある。

## 左右の移行候補の速度式を評価する

PCで使う式は左右共通の1本。動画で足縁が交代した時刻を $T$ とし、$T-50$ msまでに制御側へ届いた値から、$T+33$ ms付近に次の支持足へ向かう胴体角速度を予測する。足縁の交代は荷重移行の目印で、鉛直荷重そのものは計測していない。

$$
\hat\omega_{後}=2.136+1.0772\,\omega_{進入}
+1.1629\,(\beta_{受け足}-\beta_{反対足})-0.11123\,I_{実測}.
$$

| 入力 | 単位と向き |
| --- | --- |
| $\omega_{進入}$ | 胴体の左右角速度（°/s）。次の支持足に向かう向きが正。出力も同じ符号で、負なら折り返している。 |
| $\beta_{受け足}-\beta_{反対足}$ | 両足とも前振りを正とした機体相対角（°）。右に移るなら右足角から左足角を引く。 |
| $I_{実測}$ | 判断時点で有効なホイール実電流（mA）。右に移るならログの符号のまま、左なら符号を反転する。 |

足姿勢が近い過去データを検索する必要はない。1回の予測は次のように、進入速度、受け足角、反対足角、方向をそろえた実電流を順に渡す。

```powershell
python -B analysis/measurement/replay_rate_windows.py --predict 30 4 0 150
```

この例では次の足へ22.42°/s残るという予測になる。両足が同じだけ前に出ても角度差は同じなので、その違いをこの式では表せない。

**歩行ログでの検証**　4試行を1本ずつ丸ごと取り置き、ほかの3試行で係数を求めて採点した。表は平均絶対誤差（°/s）。追加5件は同じ4試行のうち1本から別に判読した区間で、元の68件と重複しない。

| 式 | 足縁交代68件 | うち実測25°/s未満の10件 | 追加5件 |
| --- | ---: | ---: | ---: |
| 現行の3項 | 8.29 | 8.07 | 13.61 |
| 初期と同じ形を再推定（進入速度、受け足角、反対足角、左右別切片） | 8.42 | 15.63 | 13.88 |
| 以前の17変数・75近傍 | 6.16 | 6.93 | 9.79 |

試行72996579の19.182秒、右向き補助通電終了の約83 ms後は、実測 −13.21°/s、取り置き予測 −6.55°/sだった。ここでは足縁の交代が確認できず、表とは別の固定時間先の検算とした。時系列全体では83 ms後に実際に逆向きだった1,039区間のうち、予測も逆向きだったのは303区間。これらは10 msずつずらした重複区間で、独立した停止回数ではない。電流係数は当時の制御で実測した関係を表す。電流指令を変更した効果や失速の検出能力は新たな実機試行での検証が必要。

<details>
<summary>既存の研究データから係数と検証結果を再計算する</summary>

現行walk7の進入中の5,947区間と、動画で交代が読めた68件から、一度だけ係数を求める。10 ms刻みの重複区間に動画イベントが埋もれないよう、時系列と動画の平均二乗誤差を等しく重み付けした。無効な電流をゼロに置換せず、該当時点を除く。採点の際は対象試行を両方の学習データから除く。追加5件は評価専用。

```powershell
$p = "analysis/local"
$e = "$p/72996579/speed-estimate"
$observed = "$p/transfer-estimate/grouped"
python -B analysis/measurement/fit_transfer_proxy.py "$p/72996579/decoded" "$e/optical-events.csv" "$p/72996579/anchors.csv" --hold-out-runs --external "$p/64352791/decoded" "$e/other-events.csv" "$p/64352791/anchors.csv" --external "$p/105712643/decoded" "$p/105712643/comparison/within-clock.csv" "$p/105712643/anchors.csv" --external "$p/302756926/decoded" "$p/302756926/comparison/within-clock.csv" "$p/302756926/anchors.csv" --out $observed
$runs = 64352791,72996579,105712643,302756926 | ForEach-Object { "$p/$_/decoded" }
python -B analysis/measurement/replay_rate_windows.py --trials $runs --observations "$observed/heldout.csv" --extra "$p/pc-trials/labels/events.csv" "$p/302756926/anchors.csv" --out "$p/pc-trials/linear"
```

ラベルの採り方は[動画とRWLOGの同期手順](../docs/SUPPORT_TRANSFER_V39.md#動画とrwlogで支持が移る前後の角速度を測る)にある。以前の線形式、75近傍の実装と当時の再現手順は[簡素化前の版](https://github.com/temesotejam/rw-walker-motion-control/tree/b6cb10c980c773148f9656c301e8846543c629f0/analysis)に保存している。

</details>
