# 本実験 結果（2026-06-17〜19, sweep 320試行 = 8方式×4ノイズ×10）

ur5e_sim / `world_frame=world` / 床z0+ACM / clean·weak·medium·strong ×10試行。
データ: `results/leaf5_sweep.csv`（読みやすい列形式・jerk/clearance込み）、要約: `results/sweep_summary.txt`。
※ TF起動失敗（`COARSE,TF,FAIL`）は集計から除外。指標は成功試行の平均。
※ 2026-06-19 に**対照2条件 hy_k5 / os_base を追加**（要因分解用）。回し方は `run_sweep_runbook.md`。

## 最終集計

※ exec/travel/clr/pos_errは平均、**EE jerkは裾が重いため中央値**（平均は外れ値に支配され誤解を招く）。

| 方式 | 成功率 | exec(s) | travel | EE jerk(中央値) | clr_min(m) | pos_err(m) |
|---|---|---|---|---|---|---|
| two_stage 単発(baseline) | 42%(16/38) | 76 | 30.6 | 0.08 | 0.015 | 8e-5 |
| two_stage +FINE best5 | 92%(35/38) | 83 | 32.7 | 0.11 | 0.012 | 8e-5 |
| two_stage +COARSE下見 | 92%(37/40) | 76 | 28.2 | 0.08 | -0.015 | 8e-5 |
| **one_stage 単発(baseline)** ★新 | **56%(22/39)** | 49 | 19.6 | 0.10 | 0.017 | 9e-5 |
| one_stage +FINE best5 | 90%(35/39) | 33 | 13.7 | 0.10 | 0.017 | 9e-5 |
| hybrid baseline | 92%(37/40) | 52 | 20.1 | 0.03 | 0.032 | 0.016 |
| **hybrid best5(travel選択)** ★新 | **95%(38/40)** | 41 | 14.2 | 0.04 | -0.00 | 0.01 |
| hybrid best5(FINE先取り選択) | 90%(36/40) | 45 | 15.4 | 0.03 | -0.001 | 0.011 |

成功率（条件×ノイズ, TF除外）は `results/sweep_summary.txt` 参照。ノイズ間の差は小さい。

## 主要な発見
1. **best-of-K は「FINE=OMPL の方式」の成功率を救済する**：
   - two_stage **42→92%**、one_stage(direct) **56→90%**。単発OMPLは確率的に衝突するIK分岐を引くが、5回引けば回避できる。**これが本実験の主張①、確定。**
2. **hybrid は単発で既に92%** → best-of-K は"成功率"でなく**"効率"に効く**：`hy_base→hy_k5` で travel **20.1→14.2(−29%)**・exec **52→41s**。FINE=Cartesian が決定的なので成功率は飽和、「5本引いて最短を選ぶ」効果が経路長・速度に出る。
3. **要因分解（"回数" vs "賢い選択"）**：hybrid で best-of-5 の選択基準を変えた対照：
   - **travel最短選択(hy_k5)** = 95% / travel 14.2 / 41s。
   - **FINE先取り選択(hy_imp)** = 90% / 15.4 / 45s。
   - → **FINE先取り選択は単純な travel最短選択を上回らなかった**（成功率・精度 pos_err中央値0mm/max~57mm ともほぼ同じ、むしろ hy_k5 が速い）。
   - **結論：成功率は"回数(best-of-K)"で決まり、選択基準の高度化は本データでは上乗せ無し。hybrid では travel最短選択で十分。**
4. **速度**：one_stage 33s < hybrid 41–52s ≪ two_stage 76–83s。
5. **経路長**：one_stage 13.7 < hybrid best5 14.2–15.4 < hybrid base 20.1 < two_stage 28–33。
6. **最終精度**：OMPL系(two_stage/one_stage)はµm級、**hybridは成功時 中央値≈0mm だが時々~5cm 手前停止**（平均~1cm はこの外れ値由来）。
7. **EE jerk(カメラのブレ, 中央値)**：**hybrid が明確に小(~0.03)**、OMPL系(two_stage/one_stage)は同程度(~0.08–0.11)。
   ※平均は外れ値(まれな暴れ経路)に支配され誤解を招く（例:directの平均62は中央値0.10）→**中央値で評価**。OMPL系は裾が重い(時々大ジャーク)点は留意。
8. ノイズ依存が小さい＝ゴールが静的TFのため。**知覚駆動ゴール（葉位置を点群推定）が今後ノイズを効かせる鍵**（docs/method_comparison_and_future.md）。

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
