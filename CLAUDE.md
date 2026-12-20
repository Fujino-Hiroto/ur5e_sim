# CLAUDE.md

ROS 2 Humble + Gazebo + MoveIt2 + RTAB-Map による
UR5e アームの植物葉への Coarse-to-Fine アプローチ実験リポジトリ。

## 詳細ドキュメント（必要に応じて参照）

| 状況 | 読むファイル |
|---|---|
| プロジェクト全体・研究背景を把握したい | `docs/project_overview.md` |
| メインノード leaf5 のパラメータや動作を確認したい | `docs/node_leaf5.md` |
| 実験を実行・再現したい | `docs/experiment_guide.md` |
| 次に実装すべきことを確認したい | `docs/todo.md` |
| スクリプトを実装・修正したい | `docs/implementation_rules.md` |
| run_bench.sh の仕様を確認したい | `docs/run_bench_spec.md` |
| 全条件sweepベンチ(run_sweep.sh)の回し方・再開・監視・起動の落とし穴 | `docs/run_sweep_runbook.md` |
| 方式比較(hybrid/OMPL)の結論・今後の最適化方針を把握したい | `docs/method_comparison_and_future.md` |
| 本実験(240試行)の結果・方式比較の数値を見たい | `docs/experiment_results.md` |
| exec_timeが数倍ばらつく原因(プランナ由来/IK由来)の分析を見たい | `docs/randomness_analysis.md` |

## 重要な注意事項

- **実験で使うノイザーは `depth_image_noiser.py`**
- **メインノードは `coarse_to_fine_go_to_leaf5`**（leaf1〜4 は `src/ur_slam_tools/src/_archive/` に移動済み）
- **`use_sim_time:=true` を必ず設定すること**
- ur5e 関連パッケージ（`Universal_Robots_ROS2_*`）はカスタマイズ済みのため
  clone でなく元の研究ワークスペースからコピーすること
