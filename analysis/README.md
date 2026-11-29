# 実測データと歩行制御の研究

新しい試行を受け取ったら、[歩行シミュレータ](simulator/simulate.py) で胴体・足の応答を評価し、[walk7の入力再生](simulator/replay_walk7.py) で同じ観測から実機の判定を再現できる。ここで比較できる範囲は、新しい入力を最初に選ぶ時点までの実測軌道に限られる。入力を変えた後の歩幅・進行方向は別の実測で確認する。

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
<summary>実測に基づくシミュレーション（23件）</summary>

| ファイル | 役割 |
| --- | --- |
| [simulator/action_model.py](simulator/action_model.py) | ログから角速度の変化を学習し、正側ピークから中心へ戻る区間で別の電流入力を試算する。 |
| [simulator/add_early_watch.py](simulator/add_early_watch.py) | 中心へ戻る途中に早めの監視角を加えた場合の検出・見逃しを比較する。 |
| [simulator/aid_current_delivery.py](simulator/aid_current_delivery.py) | 左向きの補助入力で、中心通過または折り返しまでに届いた電流を積分する。 |
| [simulator/arrival_calibration.cpp](simulator/arrival_calibration.cpp) | 右へ揺れる際の到達エネルギーと入力選択の本体コードをPCから呼び出す。 |
| [simulator/arrival_calibration.py](simulator/arrival_calibration.py) | 過去の中心通過と到達点にモデルを合わせ、右向き入力の本体判定を再生する。 |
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
| [simulator/walk7_detectors.cpp](simulator/walk7_detectors.cpp) | walk7の本体側観測判定を、実測データでPC上から動かす。 |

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
<summary>足角・計測の分析（7件）</summary>

| ファイル | 役割 |
| --- | --- |
| [measurement/analyze_energy_neutral_v14.py](measurement/analyze_energy_neutral_v14.py) | 足角を固定して重心高さの谷と左右の接触が切り替わる角度を比較する。 |
| [measurement/analyze_foot_latency.py](measurement/analyze_foot_latency.py) | ログにあるカメラの取得・処理・制御受領の時刻から各段階の遅れを集計する。 |
| [measurement/audit_walking_foot_measurements.py](measurement/audit_walking_foot_measurements.py) | 歩行中の足角の有効率、欠測間隔や観測時刻を実測ログで調べる。 |
| [measurement/replay_periodic_foot.py](measurement/replay_periodic_foot.py) | 過去の足角が制御側に届いた時刻に合わせて定周期推定器を再生する。 |
| [measurement/measure_transfer_speeds.py](measurement/measure_transfer_speeds.py) | 動画のLEDとRWLOGを同期し、観察した接地・離地の区間前後で胴体角速度、進入時の左右足角、通電状況を取り出す。 |
| [measurement/replay_video_pose.py](measurement/replay_video_pose.py) | 動画と同じ時刻の左右足角・胴体姿勢を使って機体のCADを正面から再生する。 |
| [measurement/fit_transfer_proxy.py](measurement/fit_transfer_proxy.py) | 動画で足縁が交代する前の観測から交代後の速度を予測し、後半と別試行で誤差を検証する。 |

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

[MASt3Rの解析フォルダー](mast3r/)には環境作成、動画ペアの推論、依存リスト、実行案内の4ファイルがある。

## 左右の移行候補の速度式を評価する

### PCで過去の揺れを再生して精度を上げる

[replay_rate_windows.py](measurement/replay_rate_windows.py) は、歩行ログを10 ms刻みで読み、制御側がその時点で受け取っていた値と、83.33 ms後のジャイロ実測値を対にする。動画で判読した交代の50 ms前を予測時点にすると、目標は交代の約33 ms後になる。入力は胴体の左右角・角速度・進む側、両足角、直前290 msまでに観測した揺れ、ホイール回転・実電流・適用済みの指令とその経過時間。予測時点以降の通電履歴は入力に加えない。訓練に使った試行だけで各量の尺度を揃え、近い運動を探して局所的な線形回帰で残る角速度を推定する。

11月29日の比較では、walk7の4記録から5,975区間、同じ±8°試験・ジャイロ校正のwalk5/6の6記録から10,174区間が得られた。隣り合う区間は重なり、独立の実機試行は計10本。各評価でwalk7の1試行を全区間まとめて取り置き、残る3試行の中で54設定を比較した。設定は説明変数6組、学習記録3通り（現行・現行と旧版・旧版のみ）、回帰3通り。内側の試行を均等に重み付けし、採点に使う試行は設定選びにも使わない。全4試行から今後のPC再生用に選んだ設定は、現行版の履歴と75近傍を使う1方式。以下の成績は毎回モデル選びもやり直した外側の予測による。

**採用した式。** 入力は17個。時点 $t$ の胴体角速度・胴体角・向き（右+1、左−1）、受け足角・反対足角、25・60・110・175・290 ms前の角速度、150 ms前の胴体角、現在のホイール回転数・実電流・適用済み電流指令、35 ms前の適用済み指令、直近の指令変更からの経過時間（上限500 ms）、その変更時の符号付き指令（ゼロへ切った場合は切る前の値）。左右揺動・ホイールの符号は受け側に揃え、足は両側とも前振りが正。学習側の平均・標準偏差で標準化した現在の状態を $z$、過去の状態を $z_i$、その83.33 ms後に実測した方向角速度を $y_i$ とする。

$$
d_i=\frac{\lVert z_i-z\rVert^2}{17},\qquad
w_i=\exp\left(\frac{-2d_i}{\max(d_{75},10^{-6})}\right),\qquad
\hat\omega_{t+83.33\,\mathrm{ms}}=\bar y_w+g^\top(z-\bar z_w).
$$

距離の小さい75点だけを使う。$d_{75}$ はその中で最大の距離。横線は重み $w_i$ による平均。各行が $(z_i-\bar z_w)^\top$ の行列を $A$、$W=\mathrm{diag}(w_i)$、全要素1のベクトルを $\mathbf 1$ とすると、局所的な傾きは次の1回の線形方程式で決まる。

$$
g=\left(A^\top W A+0.25\textstyle\sum_i w_i\, I\right)^{-1}
    A^\top W(y-\bar y_w\mathbf 1).
$$

例えば試行72996579の4.915秒を、その試行を外した75近傍で再生すると、過去75点で実際に残った速度の加重平均が24.2155°/s、現在との状態差による補正が−4.1149°/sで、予測は20.1007°/s（実測17.1330°/s）。この75近傍固定で68件を再生したMAEは6.16°/s、追加5件は9.79°/s。75の選定には元の68件全体の比較を使っているので、性能判断には下表の二重の試行分割による結果を用いる。

| 評価対象 | 前の式の平均絶対誤差 | 時系列からの予測 |
|---|---:|---:|
| 同期した足縁の交代68件 | 8.00°/s | 6.61°/s |
| うち実測25°/s未満の10件 | 14.03°/s | 7.13°/s |
| 追加で判読した5件（同じ302756926の別区間） | 12.55°/s | 8.48°/s |

外側4試行の68件では左35件の誤差6.24°/s、右33件は7.00°/s。4試行中3試行で改善し、105712643は8.17→8.35°/s。実測17.13°/sを45.20°/sと予測した72996579の4.915秒は20.33°/sになった。追加5件は動画のフレーム396〜442から新たに抽出。302756926全体を外して設定（旧版も使用、200近傍）と学習を固定してから評価し、5件中3件で誤差が小さくなった。撮影時刻を与えず機体信号から予告でき、同期を考慮しても交代より前に入力が揃った既存37件でも、同じ外側の各モデルで8.57→6.49°/s。37件は別の実機試行数に加算しない。

実際に失速した終盤も照合した。72996579の19.182秒、最後の右向き救済が終わる時点から約83 ms後について、試行を取り置いて選んだモデルは右へ11.34°/s、75近傍固定では右へ10.92°/sと予測したが、実際は左へ13.21°/sだった。この時点には動画で確定した支持移行はなく、固定時間先のジャイロ予測として別集計。失速や逆転の判定、異なる追加通電を仮定した将来予測は確立していない。

研究PCで下の手順を使う。追加映像の行を含まない元の68件は、次節の `--hold-out-runs` コマンドで生成する。旧版ログは `tools/convert_rwlog_to_csv.py` で各試行の `decoded` 相当ディレクトリに展開しておく。

```powershell
$p = "analysis/local"
$runs = 64352791,72996579,105712643,302756926 | ForEach-Object { "$p/$_/decoded" }
$priorRuns = 31326458,33863489,34374950,38871004,41018458,44453706 | ForEach-Object { "$p/pc-trials/dense/older/$_" }
$observed = "$p/transfer-estimate/grouped/heldout.csv"
python -B analysis/measurement/replay_rate_windows.py --trials $runs --history $priorRuns --observations $observed --search --out "$p/pc-trials/search"
python -B analysis/measurement/replay_rate_windows.py --trials $runs --history $priorRuns --observations $observed --neighbors 200 --use-history --extra "$p/pc-trials/labels/events.csv" "$p/302756926/anchors.csv" --out "$p/pc-trials/five"
```

### 4試行で求めた歩行中の近似式（11月29日）

外部動画で左右の足縁の浮き方が入れ替わる時刻を支持移行の目印とし、その50 ms前までに制御側が受け取った値から、目印の約33 ms後の胴体の左右角速度を返す。次の支持側を正とする側方傾斜を $\theta$（機械的0°基準）、同じ向きの角速度を $v$ とする。$\beta_{受}$ は次の支持足、$\beta_{他}$ は反対足の機体相対角で、どちらの足も前振りを正とする。角度は度、速度は度/秒。

$$\hat v_{後}=b_s+0.4843v-3.3092\theta+0.2155\beta_{受}-3.2557\beta_{他},\qquad b_L=16.5658,\quad b_R=15.9641.$$

係数は4試行68件に合わせた。精度評価は毎回1試行を丸ごと取り置き、残る3試行だけで係数を求め直した。平均絶対誤差は左35件で6.90°/s、右33件で9.16°/s、全体8.00°/s。絶対誤差の90パーセンタイルは15.89°/s。例として302756926の3.358秒の右への交代は、同試行を取り置いた式で36.43°/s、観測42.83°/sだった。速度・胴体角だけでも全体7.62°/sで、両足角を足したことによる精度の向上は確認できていない。全68件中57件は観測窓に通電が重なった。速度の実測範囲は15.40〜63.43°/s、受け足角の範囲は左−0.07〜+3.53°、右+0.71〜+4.69°で、右足が10°を超えて戻りが失敗した局面はこの式の検証範囲外。式はこの制御で歩行中の交代を近似する。実荷重の移動時刻、無通電時の損失、入力を変えたときの速度は未同定。

遅い交代では残る勢いを大きく見積もる例がある。72996579の4.915秒に右へ移った例は、その試行を取り置いた式で45.20°/sと予測したが、実測は17.13°/sだった。これは4試行で最大の過大予測。失速を防ぐ入力の要否をこの式だけで決める性能は確認できていない。

研究PCで次のコマンドを実行すると、全試行の係数と試行別・左右別の誤差が `grouped.json` に、取り置き試行の予測と実測値が `heldout.csv` に出る。`within-clock.csv` は独立に照合できたLEDの範囲に収まる画像ラベル。

```powershell
$p = "analysis/local"
$e = "$p/72996579/speed-estimate"
python -B analysis/measurement/fit_transfer_proxy.py "$p/72996579/decoded" "$e/optical-events.csv" "$p/72996579/anchors.csv" --hold-out-runs --external "$p/64352791/decoded" "$e/other-events.csv" "$p/64352791/anchors.csv" --external "$p/105712643/decoded" "$p/105712643/comparison/within-clock.csv" "$p/105712643/anchors.csv" --external "$p/302756926/decoded" "$p/302756926/comparison/within-clock.csv" "$p/302756926/anchors.csv" --out "$p/transfer-estimate/grouped"
```

### 最初の試行で決めた係数の再現

この解析では、足縁の左右交代を動画だけで特定し、どちらの足が低く見えるようになったかを記録する。力学的な荷重移行時刻は未観測。次の例は、72996579の前半で係数を決め、その後半と別試行64352791で同じ係数を検証する。

```powershell
$trial = "analysis/local/72996579"
$other = "analysis/local/64352791"
$data = "$trial/speed-estimate"
python -B analysis/measurement/fit_transfer_proxy.py "$trial/decoded" "$data/optical-events.csv" "$trial/anchors.csv" --split-s 6 --external "$other/decoded" "$data/other-events.csv" "$other/anchors.csv" --out "$data"
```

動画のラベルCSVに `run_start_us,apparent_lower_side_after,frame_lo,video_lo_ms,video_hi_ms` を入れる。左右は機体基準でL/R、時刻は左右の足縁下の帯幅差が符号を変える最後の旧側・最初の新側の画像時刻。左右とも十分な差が連続2コマ見えることを求めた。72996579の差のしきい値は3画素と投影足幅の3.5%の大きい方。LEDの対応表 `anchors.csv` は [動画とRWLOGの測定手順](../docs/SUPPORT_TRANSFER_V39.md#動画とrwlogで支持が移る前後の角速度を測る) に従う。

各イベント区間の中央を基準とし、50 ms前に制御側へ届いていた足角とジャイロ、約33 ms後の最初の新しいジャイロ標本を使う。足角の鮮度上限は75 ms、角速度は移行候補側へ向かう向きを正とする。左右別切片を持ち、進入速度・受け足角・反対足角の傾きは左右共通。学習データ内の各側の平均を引いて尺度を揃え、リッジ係数1で進入速度の傾きは1、足角の傾きは0に向けて正則化する。将来決まった通電は説明変数に加えず、実際の指令の重複と電流の大きさを各行に残す。

`fit.json` に係数、左右別誤差、学習時の観測範囲、LED時計の許容端点と画像区間の両端・中央を組み合わせた感度を保存する。感度は同じ係数・共通に採点できるイベント間で比較し、統計的な信頼区間とは区別する。`predictions.csv` に個々の実測と予測を出す。時計を画像で与えた条件での予測であり、機体が荷重移行を事前に検出できるかは別途検証する。
