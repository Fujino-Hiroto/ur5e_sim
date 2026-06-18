# run_sweep.sh 実行ランブック（本実験ベンチの回し方・確定版）

> 方式×ノイズの**全マトリクスを一括・無人で回す**実験ランナー `scripts/run_sweep.sh` の、
> 実際にうまくいった起動手順・堅牢化・再開・監視・出力をすべて記録したもの。
> （旧 `run_bench.sh`＝1条件ずつ回すランナーの仕様は `run_bench_spec.md` / `run_bench_impl.md`。
>  本ファイルは**全条件を一発で回す sweep 版**の確定運用記録。）

---

## 0. これは何か / いつ使うか

- **目的**: `{方式} × {ノイズ} × {試行回数}` を一括で連続実行し、`results/leaf5_sweep.csv` に追記する。
- **特徴**:
  - 試行ごとに **Gazebo / MoveIt / SLAM / arc_sweep を毎回フル再起動**（試行間の状態汚染を防ぐ）。
  - **再開可能**（done 済み試行はスキップ）。途中で落ちても／PC を持ち歩いても、再投入で続きから。
  - 全フェーズに **timeout** と **網羅的プロセス kill ＋ /dev/shm 掃除** を入れて長時間無人運転に耐える。
- 本実験(2026-06-17〜18)はこれで **6方式 × 4ノイズ × 10 = 240試行** を完走。
  その後 **対照2条件(hy_k5, os_base)** を追加し **8方式 × 4 × 10 = 320**（うち新規80）に拡張。

ファイル: `scripts/run_sweep.sh` / 集計: `scripts/analyze_bench.py` / 結果: `results/leaf5_sweep.csv`

---

## 1. 起動方法（★ここを間違えると即終了する）

### 1-1. 正しい起動コマンド

ワーキングディレクトリが `/home/fujino/ur5e_sim` の状態で、**絶対パス**で起動する：

```bash
bash /home/fujino/ur5e_sim/scripts/run_sweep.sh > /tmp/sw.log 2>&1
```

- スクリプト先頭で自分で `source install/setup.bash` するので、事前 source は不要。
- 進捗は `/tmp/sw.log`（および `results/run_sweep_rows.txt`, CSV）に出る。

### 1-2. バックグラウンド/無人で回すときの注意（実際にハマった点）

エージェント(Claude Code)や非対話シェルで **バックグラウンド起動**する場合：

| やってはいけない | なぜ | 正しいやり方 |
|---|---|---|
| `cd /path && bash ...` のように **`cd` を複合コマンドに混ぜる** | バックグラウンド実行下では権限プロンプトが出て**自動拒否→即 exit 1**（ログファイルすら作られない） | `cd` を使わず**絶対パスでスクリプトを直接指定** |
| 起動前に `pkill` / `rm /dev/shm/*` を同じコマンド行に混ぜる | 同上（プロンプト誘発） | クリーンアップはスクリプト内の `kill_run`(trap) に任せる。手動で消したいときは**別行・別コマンド**で |
| `nohup ... &` や `setsid ... &` で二重に裏に回す | 親シェル終了時に道連れ／検知が壊れる | バックグラウンド機構（run_in_background 等）に**そのまま** `bash <abs path>` を渡す |

> 教訓: 「空ログ＋即 exit 1」は**だいたい `cd` 等のプロンプト自動拒否**。スクリプト自体は `bash -n` で構文OK・フォアグラウンドでは正常に動く、で切り分け可能。

### 1-3. 自分のターミナルから回すとき

普通に：
```bash
cd /home/fujino/ur5e_sim
bash scripts/run_sweep.sh | tee /tmp/sw.log
```
（対話シェルなら `cd` も pkill も問題ない。注意が要るのは無人/バックグラウンド時だけ。）

---

## 2. 何条件を回すか（CONDS）

`run_sweep.sh` 冒頭の表（`label|planning_mode|coarse_plan_samples|fine_plan_samples|coarse_select_by_fine_fraction`）：

| label | mode | COARSE samples | FINE samples | FINE先取り選択 | 意味 |
|---|---|---|---|---|---|
| ts_base | ompl_two_stage | 1 | 1 | false | two_stage 単発ベースライン |
| ts_f5 | ompl_two_stage | 1 | 5 | false | FINE だけ best-of-5 |
| ts_cf | ompl_two_stage | 5 | 5 | (total最短) | COARSE+FINE 両 best、COARSE は FINE-OMPL 下見で全体最短選択 |
| hy_base | hybrid | 1 | 1 | false | hybrid 単発ベースライン |
| hy_imp | hybrid | 5 | 1 | **true** | best-of-5 **かつ** Cartesian fraction 先取り選択 |
| os_imp | ompl_direct | 1 | 5 | false | direct（COARSEなし）の FINE best-of-5 |
| **hy_k5** | hybrid | 5 | 1 | false | 対照: best-of-5 だが先取りなし(joint_travel 最小選択)。`hy_base→hy_k5→hy_imp` で要因分解 |
| **os_base** | ompl_direct | 1 | 1 | false | 対照: direct 単発。`os_base→os_imp` で direct への best-of-K 効果 |

- ノイズ = `clean / weak / medium / strong`（パラメータは `noise_args()` 参照。`run_bench_spec.md` 準拠、seed=42 固定）。
- 試行回数 = スクリプト内 `TRIALS=10`。
- 条件を**足すだけ**で良い（CONDS に1行追加）。done 済みは自動スキップなので、新規分だけが走る。
  集計ツール `analyze_bench.py` 側にも `CONDS / LABEL / colors` を追記すること。

---

## 3. 1試行のシーケンス（do_one_run、毎回フル再起動）

順に起動し、`coarse_to_fine_go_to_leaf5` 完了後に**全プロセスを kill** する：

| # | 起動するもの | 待機/timeout |
|---|---|---|
| 0 | TF publisher ×4（world→plant_base→leaf_target→shot→view） | なし |
| 1 | `ur5e_gazebo.launch.py` | `/clock --once`(timeout 60) ＋ 15s |
| 2 | `ur5e_moveit.launch.py` | 18s |
| 2.5 | `set_floor_z0_acm.py`（床 z=0 ＋ base↔床 ACM） | timeout 30 ＋ 2s |
| 3 | `depth_image_noiser.py`（`noise_args $noise`） | 3s |
| 4 | `ur5e_slam.launch.py`（RTAB-Map） | 20s |
| 5 | `cloud_gate.py` | 5s |
| 6 | `arc_sweep_jointtraj.py`（首振りで点群収集→OctoMap 構築） | **timeout 90** |
| 6.5 | `/set_cloud_gate false`（地図凍結。timeout-kill 時に gate が ON 残りするため明示 OFF） | timeout 10 |
| 7 | **`coarse_to_fine_go_to_leaf5`**（本体。CSV 出力） | **timeout 300** |
| 8 | `kill_run`（後述）→ `SETTLE=8s` | — |

本体のパラメータ（抜粋・固定運用値）:
- `coarse_planning_time:=15.0 fine_planning_time:=10.0 view_planning_time:=5.0`
- `coarse_fine_eval_samples:=5`（COARSE 下見の FINE 試算回数）
- `fine_orient_mode:=blend fine_orient_blend_alpha:=0.7`
- `fine_cartesian_eef_step:=0.002`, `fine_cartesian_eef_step_candidates:=[0.002,0.005,0.01]`, `min_fraction:=0.60`, `avoid_collisions:=true`
- vel/acc scale 全段 0.05、`tf_timeout_sec:=10.0`、`state_sync_sleep_ms:=300`
- CSV: `csv_enable:=true csv_flush_each_row:=true csv_path:=$CSV csv_run_id:=$rid`
- `planning_mode / coarse_plan_samples / fine_plan_samples / coarse_select_by_fine_fraction` は CONDS から注入。

---

## 4. 堅牢化（長時間無人運転で効く対策）

`kill_run()`（各試行後と EXIT trap で実行）が以下を毎回行う：

1. **PGID kill**: `setsid` で起こした各プロセス群を `kill -- -PGID` → 3s後 `kill -9`。
2. **名前ベース nuke**: `ros2 launch` が別 PGID に残すノードを名前で `pkill -9`：
   `coarse_to_fine_go_to_leaf5 / arc_sweep_jointtraj / depth_image_noiser / cloud_gate / set_cloud_gate / "ros2 launch ur_slam" / move_group / rtabmap / rgbd_sync / rtabmap_viz / robot_state_publisher / ros2_control_node / controller_manager / spawner / gzserver / gzclient / static_transform_publisher / rviz2`。
3. **/dev/shm 掃除**: `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`。
   → これを怠ると FastDDS の共有メモリセグメントが溜まり、新規ノードが
   `RTPS_TRANSPORT_SHM (open_and_lock_file failed)` で通信不能になり**ハング**する（実際に発生済み）。
4. 各フェーズに timeout（arc_sweep 90s / 本体 300s 等）。稀にコントローラが結果を返さず無限待ちになるため。

> `set -uo pipefail`（`-e` は付けない）。個別コマンド失敗で全体を止めないため。
> 先頭に**裸の `pkill`** を置かない（errexit/プロンプトで起動前に死ぬ事故があった）。

---

## 5. 再開（途中で止まっても続きから）

- 実績は **`results/run_sweep_rows.txt`**（`$ROWS`、永続）に `rid exit wall` 形式で追記。
- メインループは各 `rid` について `grep -qE "^${RID} " "$ROWS"` で**done 判定→スキップ**。
- CSV (`results/leaf5_sweep.csv`) と ROWS は起動時に **truncate しない**（`touch` のみ）＝実績保持。
- したがって**同じコマンドを再投入するだけ**で続きから走る。条件追加時も既存分はスキップ、新規分だけ実行。
- PC を別の場所へ移動するとき: 一旦止めて移動 → 着いたら同じコマンドを再投入、で OK。

---

## 6. 監視（今どこ？を見る）

```bash
# 進捗ログ末尾（skip / progress / exit=）
tail -f /tmp/sw.log

# 何試行終わったか（rid 単位）
wc -l results/run_sweep_rows.txt
grep -E "hy_k5|os_base" results/run_sweep_rows.txt   # 新条件の進捗

# 実プロセスが生きているか
pgrep -af "run_sweep.sh"; pgrep -af "gzserver|move_group"

# 各起動のエラー確認
tail /tmp/sweep_gazebo.log /tmp/sweep_moveit.log /tmp/sweep_slam.log
tail /tmp/sweep_leaf5_<rid>.log     # 本体ノードのログ（試行別）
```
- 「`## BLOCK cond=X noise=Y`」が出たらその条件ブロックに入った合図。
- Gazebo が生きている合図: `gzserver ... Connected to gazebo master / Loading world file`。

---

## 7. 出力ファイル

| パス | 内容 |
|---|---|
| `results/leaf5_sweep.csv` | 全試行の生データ（列: sample/plan_t/exec_t/joint_travel/clearance_min,mean/jerk(関節RMS,max,EE)/pos_err/detail …）。`csv_run_id` で試行識別 |
| `results/run_sweep_rows.txt` | `rid exit wall秒` 一覧（再開の done 判定に使う） |
| `/tmp/run_sweep_result.txt` | BLOCK 見出し＋末尾サマリ（`$OUT`、起動時 truncate） |
| `/tmp/sw.log` | コンソール全文（手動リダイレクト時） |
| `/tmp/sweep_{gazebo,moveit,slam,gate,arc,noiser}.log` | 各起動の最新ログ（毎試行上書き） |
| `/tmp/sweep_leaf5_<rid>.log` | 本体ノードの試行別ログ |

---

## 8. 集計

```bash
python3 scripts/analyze_bench.py            # 既定 results/leaf5_sweep.csv -> results/figures/
```
- TF 起動失敗(`COARSE,TF,FAIL` 行を持つ試行)は**集計から除外**。
- 図: `fig1_success.png`（方式別成功率）/ `fig2_success_by_noise.png` / `fig3_tradeoff.png`（exec・travel は平均、**EE jerk は中央値**）＋ 箱ひげ図。
- **EE jerk は必ず中央値で語る**（平均はまれな暴れ経路の外れ値に支配され誤解を招く。詳細 `experiment_results.md`）。

---

## 9. クイックチェックリスト（無人で回す前）

- [ ] cwd が `/home/fujino/ur5e_sim`、`install/setup.bash` がある（ビルド済み）
- [ ] 起動コマンドに **`cd` を混ぜていない**（絶対パスでスクリプト直指定）
- [ ] 残存 ROS プロセス無し（`pgrep gzserver` が空）／ `/dev/shm/fastrtps_*` が溜まっていない
- [ ] 追加条件があれば CONDS と `analyze_bench.py` の両方に登録した
- [ ] 監視は `/tmp/sw.log` と `results/run_sweep_rows.txt` を見る
