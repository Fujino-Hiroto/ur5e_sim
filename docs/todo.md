# TODO

## 完了したこと

- [x] 環境構築（ur5e 関連パッケージのコピー・colcon build）
- [x] ドキュメント整理（CLAUDE.md + docs/）
- [x] 問題の原因分析（IK ブランチ跳び・345度問題）
- [x] moveit_kinematics.yaml を正しい場所に配置
- [x] CMakeLists.txt を実際のファイル配置に合わせて修正・ビルド確認済み
- [x] leaf1〜4 を `src/ur_slam_tools/src/_archive/` に移動済み（削除ではなくアーカイブ）
- [x] 不要ファイルの削除（go_to_leaf.cpp / pointcloud_noiser.py / scripts/ / leaf4_moveit_kinematics.yaml）
- [x] TODO-1: run_bench.sh **実装済み**（ただし end-to-end 未成功・未評価。後述）
- [x] route1: OctoMap 取り込み **配線済み**（`sensors_3d.yaml`。新規実装は不要・後述）
- [x] TODO-2: COARSE best-of-K 計画（**FINE fraction で選択**）✅実装＆検証済み（IKブランチ2分岐→FINE精度劣化を解消。5/5 fraction=1.0・µm。詳細は下記）
- [x] 床コリジョン修正（上面 z=0 + base↔床ACM）✅ 肘-地面衝突/COARSE -4 を解消（commit 60ac561）
- [ ] TODO-3: analyze_bench.py

---

## 現状サマリー（2026-06-16 再評価 / 基準ワークスペース確定）

- **正規ワークスペース = `/home/fujino/ur5e_sim`**（UR系3パッケージ・install健全・Gazebo起動可）。
  `~/workspaces/ur_slam_ws` は `Universal_Robots_ROS2_*` が src ごと欠落しリンク切れで起動不可。
- **卒研の実評価データ（成功CSV＋寄与分析）は `ur_slam_ws/results` 側**（2026-01月・手動実行・`world_frame=world`）。
  ur5e_sim/results には 4/10 の自動bench失敗ログのみ。
- **run_bench.sh**: 実装済みだが 4/10 の試行は全て SKIP/FAIL（SUCCESS=0）。
  bench 仕様は `world_frame=base_link`、失敗は COARSE `CONTROL_FAILED(-4)` / FINE `PLANNING_FAILED(-2)`。
  ※bench はまだ正式評価していないため、現時点で未成功は問題視しない。
- **route1 = 既に稼働中**: `ur_moveit_config/config/sensors_3d.yaml` が
  `PointCloudOctomapUpdater` を `point_cloud_topic: /planning_cloud` で構成し、
  `ur5e_moveit.launch.py → ur_moveit.launch.py` の move_group に注入済み。
  → 起動中に `/octomap_*`・`/moveit/filtered_cloud`・`/monitored_planning_scene` が publish される。
- **点群の実測（2026-06-16・首振り中）**:
  `/planning_cloud`・`/cloud_obstacles` とも frame_id=`world`、約 0.33 / 0.6 Hz。
  両者 world 固定のため OctoMap 取り込みに TF 変換は不要。

### 追記（2026-06-17 ライブ検証）
- **clean / hybrid / `world_frame=world` で coarse_to_fine が end-to-end 成功**（COARSE→FINE→VIEW 完走, exit=0）。
  → 4/10 bench 全滅は本質不具合ではなく **`world_frame=base_link` の設定差**が主因の可能性大。アーム動作自体は ur5e_sim で動く。
- ただし **FINE が fraction=0.795 で止まり、葉手前 5.6cm / 24° ずれ**（卒研 hybrid は fraction=1.0・pos_err 12µm）。
- **原因＝COARSE終端の IK ブランチ2分岐**（同一ポーズ・別関節解）。手首姿勢クラスにより FINE Cartesian の通り方が変わる
  （悪クラス→fraction削れ、良クラス→1.0）。COARSE は `setPoseTarget`（ポーズのみ固定／関節未固定）のため分岐する。
  ※「ゴール固定」はタスク空間の話で、**関節空間は未固定**。

### 方向性（差分・優先順）
1. **TODO-2（COARSE 関節固定 / seed_joints）を最優先に格上げ**。`setJointValueTarget`等で良ブランチに固定し
   fraction=1 を安定再現。これでアプローチ精度回復＋全ランが定義上比較可能になる（IK分岐はゴールが静的でも知覚駆動でも残るので独立に必要）。
   - 補助: COARSE終端の関節6値を CSV に追加ログ → 2クラスタを実データで可視化（軽量・分類はこの6値で足りる。rosbagは不要）。
2. route1 の **動作確認・チューニング**（octomap_resolution / max_range / cloud_gate 連動、衝突回避への寄与）。
   FINE 劣化への octomap 寄与切り分けは `fine_cartesian_avoid_collisions` on/off で（COARSE終端ポーズは同一なので within-session 比較で十分）。
3. 再現性ある計測基盤: rosbag で `/planning_cloud`(+TF) を固定 → run_bench を N 試行 → TODO-3(analyze_bench.py) で**分布比較**
   （OMPL は確率的なので単発比較は不可。N試行統計が本筋）。
4. 既存手動結果（ur_slam_ws/results）の扱い（集約 or 自動再現）を決定。

### 本実験【2026-06-18 完了 ✅】
- 6方式(ts_base/ts_f5/ts_cf/hy_base/hy_imp/os_imp) × 4noise × 10 = 240試行 完走。
- 結果: `docs/experiment_results.md` / 生データ `results/leaf5_sweep.csv` / 要約 `results/sweep_summary.txt`。
- 要点: best-of-K が two_stage を 42%→92% に救済。hybrid は最速・EEブレ最小だが最終位置~1cm。
  one_stage は速いがEEジャーク過大。卒研two_stage(~65%/156s)比 +27pt・約2倍速。
- 長時間運用で潰したバグ: arc_sweepハング(timeout化), /dev/shm fastrtps枯渇(毎試行掃除),
  プロセス見かけ累積(pgrep誤カウント), TF起動レース(集計除外)。`scripts/run_sweep.sh` は再開可能。
- 残課題: ① TODO-3 analyze_bench.py（箱ひげ図等の正式集計ツール。今回はアドホック集計）
  ② GPU機＋密モデルで hybrid↔OMPL の逆転点を測る ③ 知覚駆動 leaf_target でノイズを効かせる。

### 当面の計画（2026-06-17 更新, ユーザ方針）
- **マージ保留**：`fix/floor-collision-z0`（床z0+ACM, FINE-fraction選択）は main に未マージのまま温存
  （改善 vs 旧挙動の**比較実験・実験動画**を撮りたい可能性があるため）。
- **次フェーズ＝OMPL-FINE系の安定化・最短化**（本実験より先に）：`ompl_two_stage` / `ompl_direct` の FINE=OMPL は
  まだ single-shot。ここに best-of-K を適用して安定化＋最短化を試す（→ TODO-4）。
- その後、うまく行った／切りの良いところで **本実験（A/B/C×noise）を時間の許す限り回し、卒研データ(ur_slam_ws/results)と比較**。

### TODO-4: OMPL-FINE/DIRECT の安定化・最短化【2026-06-17 実装・比較済み】
実装済み:
- **FINE/DIRECT に best-of-K**（`fine_plan_samples`, 選択=joint_travel最小）。
- **選択ロジックを統一コスト方式(CandEval, cost小ほど良)にリファクタ**し mode別評価:
  - hybrid       : cost=(FINE Cartesian fraction≈1 ? coarse_travel : 大)。**Cartesian下見は hybrid 専用にgate**。
  - ompl_two_stage: cost = coarse_travel + min(FINE-OMPL travel, K回下見)。**全体最短**（`coarse_fine_eval_samples`, 既定3）。
  ※ two_stage で Cartesian下見を使うのは誤り（OMPLは障害物を回り込めるのに直線無障害を要求してしまう）→ 修正済。

比較結果（two_stage, FINE-OMPL aware, フル再起動）:
- single-shot(samples=1) vs best-of-5: 成功 2/5→4/5(失敗1はTF flake)、FINE計画失敗 3→0、FINE travel 平均 21.4→12.9、exec 61→36s。**best-of-K は明確に有効**。
- `coarse_fine_eval_samples` **3 vs 5**: 合計travel 20.9 vs 20.6（**差なし**）、計画オーバーヘッド 13.3s vs **19.3s**（増）。→ **eval を3超に増やす価値は薄い（収穫逓減）。既定3が妥当**。
- 残存課題: **FINE-OMPL の実行失敗(-4)**が稀に出る（plan成功→exec abort）。対策候補=FINE に exec失敗リトライ(max_tries>1) / 実行前の妥当性チェック。
- hybrid(FINE=Cartesian)は 5/5・µm・-4なしで段違いに安定。卒論の hybrid vs ompl 比較ではこの安定性差自体が論点。

未着手候補: `max_joint_step`閾値で跳び除外(なめらか化), OMPL最適化planner(RRT*等), ジャークスコア。

### 評価指標・CSV【2026-06-17 実装済み ✅】
- **CSV可読化**: `detail` の key=value を専用列へ自動展開（commit e6ae787）。
- **ジャーク**: 関節 jerk_rms/jerk_max ＋ EE ee_jerk_rms/ee_jerk_max（計画軌跡ベース）。EE jerkが滑らかさをよく判別。
  ※ jerk_maxは固定accel下でTOTG由来の定数(2.5)に張り付く＝速度可変時に有意化する想定で保持。
  ※ 関節ノイズ等「実際の動き」を厳密評価する段では /joint_states 録画ベースに切替予定（現状は計画ベース）。
- **クリアランス**: clearance_min(最危険)／clearance_mean(平均安全)。unpadded幾何距離・ACM考慮・負値保持（commit ce5da0a）。

### 将来マイルストーン
- **軌跡可視化 GUI**：シミュレーション環境上に 10 試行分の軌跡を重ねて表示するアプリ（比較・動画用）。
- 評価指標の発展：clearance/jerk を best-of-K の多目的選択スコアに組込む、実行(/joint_states)ベースのjerk。
- **知覚駆動の `leaf_target` 推定**（現状は人手の static_transform_publisher で葉位置を事前付与）。
  RGB-D/点群から葉をセグメンテーションし **葉の中心＋法線（正面方向）を推定して `leaf_target` を動的算出** する知覚ノードを追加。
  leaf5 は `leaf_target` TF を読むだけなので **static publisher を知覚ノードに差し替えるだけのドロップイン交換**で移行可能（leaf5 無改修）。
  → 計画パイプライン安定化の **後** に着手。先に入れるとゴールが揺れて計画の評価ができなくなるため。

---

## TODO-1: `scripts/run_bench.sh`（自動実験スクリプト）

引数: `CONDITION`（A/B/C/D）, `NOISE`（clean/weak/mid/strong）, `N_TRIALS`（試行回数）

各試行でやること:
1. Gazebo のアームを home 姿勢にリセット
2. depth_image_noiser を NOISE に合わせた設定で起動
3. arc_sweep_jointtraj.py で首振りスキャン
4. coarse_to_fine_go_to_leaf5 を CONDITION に合わせたパラメータで実行
5. CSV に結果追記（csv_run_id に条件・ノイズ・試行番号を含める）
6. ノイザーを停止

---

## TODO-2: COARSE best-of-K 計画（FINE fraction で選択）【2026-06-17 実装＆検証完了 ✅】

**方針変更**: 元案（FINE で seed_joints）は FINE 連続性のみで COARSE のブランチ選択を制御できないため、
**COARSE 側で best-of-K 選択**に再定義（ユーザ提案）。

実装（`coarse_to_fine_go_to_leaf5.cpp` / `plan_and_execute_pose_with_retry`）:
- COARSE を **K回計画（実行はしない）→ 各候補の joint_travel・max_joint_step・qend(終端関節6値) を CSV ログ
  → joint_travel 最小の候補のみ実行**。
- 新パラメータ `coarse_plan_samples`（既定 5、1で旧 first-success 挙動）。
- CSV イベント追加: `CAND/PLANNED`（候補ごと, detail に `sample= joint_travel= max_joint_step= qend=[..]`）、
  `SELECT/OK`（採用 sample）。最終実行は従来どおり `TRY/SUCCESS`。
- 計画は安価(~0.1s)・実行(~50s)は1本のみなので K=5 でも +1s 程度。
- ビルド確認済み（`colcon build --packages-select ur_slam_tools` OK）。

検証結果（2026-06-17, clean/hybrid/world_frame=world, 毎回フル再起動×5, 観察併用）:
| RUN | 手首(観察) | wrist_1(正規化) | FINE fraction | pos_err |
|---|---|---|---|---|
| 2,5 | 上 | ≈ −1.4 | **1.000** | 8–10µm |
| 1,3 | 下 | ≈ +1.5 | **0.78–0.80** | 5–6cm |
| 4   | （COARSE実行 -4 失敗, travel≈19.3 の異常分岐） | +3.07 | — | — |

**確定事項**:
- **COARSE の手首姿勢が FINE 精度を決める**（ユーザ仮説どおり）。判別器は **wrist_1**：≈−1.4(負/上)=良(fraction1.0)、≈+1.5(正/下)=悪(0.79)。2解は約2.9rad の手首フリップ（＝345度問題）。
- **joint_travel 最小での選択は誤り**（min-travel 7.37 でも“下”を引き 0.795）。travel は良/悪を分けない。
- 単発(samples=1)では“上/下”がランダムに出る（5回中 上2/下2/失敗1）。

**最終実装（採用）**:
- COARSE を K 回計画（実行せず）→ **各候補の終端関節姿勢を仮の開始状態にして FINE の `computeCartesianPath` fraction を試算（dry-run, 実行なし）**。
- 選択 = **FINE fraction 最大**、同点(±1e-3)は **joint_travel 最小**（辞書式）。`fine_score==nullptr` なら旧 joint_travel 選択にフォールバック。
- 新パラメータ: `coarse_plan_samples`(既定5), `coarse_select_by_fine_fraction`(既定true, candidates>1で有効)。
- 下見ゴールは純look-at(候補非依存)。CSV: `CAND/PLANNED` に `fine_frac=`、`SELECT/OK` に `select_by= fine_frac=`。

**検証（2026-06-17, 床z0+ACM併用, フル再起動×5）**: **5/5 で FINE fraction=1.000・pos_err 8–13µm**。
各回 5候補中の fraction=1.0 群から travel 最小を自動選択（例: RUN1 候補[0.70,1.0,1.0,0.70,1.0]→travel最小の1.0=sample2 を実行）。
※以前 single-shot で出ていた “下”分岐(0.79/5–6cm)・COARSE -4 はいずれも解消。

将来オプション: 知覚駆動 leaf_target でもそのまま有効（下見ゴールを毎回算出するだけ）。seed_joints(IKシード)は別途温存。

---

## TODO-3: `scripts/analyze_bench.py`（結果集計スクリプト）

CSV の `detail` カラム（`plan_t=X exec_t=X joint_travel=X ...`）をパースして:
- 条件・ノイズ別に `exec_t`・`joint_travel`・`pos_err_m` を集計
- 箱ひげ図（matplotlib）と比較表を出力
- 成功率（FINE の status が SUCCESS の割合）も集計
