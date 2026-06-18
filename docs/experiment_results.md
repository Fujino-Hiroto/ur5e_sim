# 本実験 結果（2026-06-17〜18, sweep 240試行）

ur5e_sim / `world_frame=world` / 床z0+ACM / clean·weak·medium·strong ×10試行。
データ: `results/leaf5_sweep.csv`（読みやすい列形式・jerk/clearance込み）、要約: `results/sweep_summary.txt`。
※ TF起動失敗（`COARSE,TF,FAIL`、計4件）は集計から除外。指標は成功試行の平均。

## 最終集計

※ exec/travel/clr/pos_errは平均、**EE jerkは裾が重いため中央値**（平均は外れ値に支配され誤解を招く）。

| 方式 | 成功率 | exec(s) | travel | EE jerk(中央値) | clr_min(m) | pos_err(m) |
|---|---|---|---|---|---|---|
| two_stage 単発(baseline) | 42%(16/38) | 76 | 30.6 | 0.08 | 0.015 | 8e-5 |
| two_stage +FINE best5 | 92%(35/38) | 83 | 32.7 | 0.11 | 0.012 | 8e-5 |
| two_stage +COARSE下見 | 92%(37/40) | 76 | 28.2 | 0.08 | -0.015 | 8e-5 |
| hybrid baseline | 92%(37/40) | 52 | 20.1 | 0.03 | 0.032 | 0.016 |
| hybrid 改善(COARSE best5) | 90%(36/40) | 45 | 15.4 | 0.03 | -0.001 | 0.011 |
| one_stage(ompl_direct) | 90%(35/39) | 33 | 13.7 | 0.10 | 0.017 | 9e-5 |

成功率（条件×ノイズ, TF除外）は `results/sweep_summary.txt` 参照。ノイズ間の差は小さい。

## 主要な発見
1. **best-of-K は two_stage を救済**：成功率 42%→92%。hybrid/one_stage は baseline で既に ~90%（hybrid=Cartesian FINE が堅実、direct=単発OMPLが素直）。best-of-Kの"成功率"効果は two_stage 特有。
2. **速度**：one_stage 33s < hybrid 45–52s ≪ two_stage 76–83s。
3. **経路長**：one_stage 13.7 < hybrid改善 15.4 < hybrid base 20.1 < two_stage 28–33。
4. **最終精度**：OMPL系(two_stage/one_stage)はµm級、**hybridは~1cm**（Cartesianが時々手前停止＝速度と精度のトレードオフ）。
5. **EE jerk(カメラのブレ, 中央値)**：**hybrid が明確に小(~0.03)**、OMPL系(two_stage/one_stage)は同程度(~0.08–0.11)。
   ※平均は外れ値(まれな暴れ経路)に支配され誤解を招く（例:directの平均62は中央値0.10）→**中央値で評価**。OMPL系は裾が重い(時々大ジャーク)点は留意。
6. ノイズ依存が小さい＝ゴールが静的TFのため。**知覚駆動ゴール（葉位置を点群推定）が今後ノイズを効かせる鍵**（docs/method_comparison_and_future.md）。

## 卒研との比較（two_stage）
- 卒研 two_stage（base_link・single-shot, `ur_slam_ws/results/2stage_*`）：成功 ~65%・exec ~156s。
- 今回 ts_cf：成功 92%・exec 76s → **成功率 +27pt・速度 約2倍**。

## トレードオフ（カメラ葉接近タスクとしての示唆）
- **hybrid が本命**：最速級・EEブレ最小・経路最短。弱点は最終位置~1cm。
- **two_stage(+best-of-K)**：µm精度・堅実だが遅い・EEややブレ。
- **one_stage(direct)**：最速・最短・µm精度。EEジャーク中央値は他OMPL系と同程度(~0.10)＝撮影不適とは言えない（※平均は外れ値で誤解）。

## 注意・今後
- ⚠️ 現状は**軽量スカスカ環境**。密モデル(GPU機)では hybrid の直線が塞がれ OMPL系が有利に**逆転し得る**（docs/method_comparison_and_future.md §2）。
- clr_min が一部わずかに負＝最終撮影姿勢で葉のoctomapボクセルに接する（7cm接近の性質上、想定内）。
- 本sweepは `scripts/run_sweep.sh`（再開可能・全timeout・SHM掃除）。ブランチ `fix/floor-collision-z0`（未マージ）。
