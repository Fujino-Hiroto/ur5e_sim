#!/usr/bin/env bash
# 大実験 sweep: 6条件 × 4ノイズ × 10試行 = 240。毎回フル再起動。world_frame=world, 床z0+ACM。
# 条件: ts_base/ts_f5/ts_cf (ompl_two_stage), hy_base/hy_imp (hybrid), os_imp (ompl_direct)
set -uo pipefail
WS=/home/fujino/ur5e_sim; RESULTS=$WS/results
CSV=$RESULTS/leaf5_sweep.csv
OUT=/tmp/run_sweep_result.txt
ROWS=$RESULTS/run_sweep_rows.txt   # 永続場所(results/)。再開時の done 判定に使う
TRIALS=10; SETTLE=8
: > "$OUT"; touch "$CSV" "$ROWS"   # CSV/ROWS は truncate しない＝再開で実績を保持
log(){ echo "[$(date '+%m-%d %H:%M:%S')] $*"; }
rec(){ echo "$*" | tee -a "$OUT"; }
set +u; source "$WS/install/setup.bash"; set -u
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:-}:/usr/share/gazebo-11/models:$WS/src/ur_slam_bringup/models"
RUN_PIDS=()
kill_run(){
  for g in "${RUN_PIDS[@]:-}"; do kill -- -"$g" 2>/dev/null || true; done; sleep 3
  for g in "${RUN_PIDS[@]:-}"; do kill -9 -- -"$g" 2>/dev/null || true; done
  # ros2 launch はノード(move_group/rtabmap/robot_state_publisher等)を別PGIDで残すため、
  # 名前ベースで全ROSノードを確実に nuke する(累積防止)。
  for pat in coarse_to_fine_go_to_leaf5 arc_sweep_jointtraj depth_image_noiser cloud_gate \
             set_cloud_gate "ros2 launch ur_slam" move_group rtabmap rgbd_sync rtabmap_viz \
             robot_state_publisher ros2_control_node controller_manager spawner \
             gzserver gzclient static_transform_publisher rviz2; do
    pkill -9 -f "$pat" 2>/dev/null || true
  done
  sleep 2
  # FastDDS の共有メモリ枯渇対策: SIGKILL では掃除されない /dev/shm の fastrtps セグメントを除去。
  # 溜まると新規ノードが RTPS_TRANSPORT_SHM(open_and_lock_file failed) で通信不能になりハングする。
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  RUN_PIDS=()
}
trap kill_run EXIT

noise_args(){
  case "$1" in
    clean)  echo "-p seed:=42 -p dropout_p:=0.0 -p block_dropout:=false -p gauss_a:=0.0 -p gauss_b:=0.0 -p enable_edge_spikes:=false" ;;
    weak)   echo "-p seed:=42 -p dropout_p:=0.01 -p block_dropout:=true -p block_count:=2 -p block_radius_px:=12 -p gauss_a:=0.003 -p gauss_b:=0.0002 -p enable_edge_spikes:=true -p edge_grad_thr:=0.40 -p edge_spike_p:=0.005 -p edge_spike_min_factor:=0.97 -p edge_spike_max_factor:=0.995" ;;
    medium) echo "-p seed:=42 -p dropout_p:=0.02 -p block_dropout:=true -p block_count:=5 -p block_radius_px:=18 -p gauss_a:=0.006 -p gauss_b:=0.0003 -p enable_edge_spikes:=true -p edge_grad_thr:=0.35 -p edge_spike_p:=0.015 -p edge_spike_min_factor:=0.96 -p edge_spike_max_factor:=0.99" ;;
    strong) echo "-p seed:=42 -p dropout_p:=0.05 -p block_dropout:=true -p block_count:=7 -p block_radius_px:=20 -p gauss_a:=0.010 -p gauss_b:=0.0005 -p enable_edge_spikes:=true -p edge_grad_thr:=0.30 -p edge_spike_p:=0.020 -p edge_spike_min_factor:=0.93 -p edge_spike_max_factor:=0.98" ;;
  esac
}

# 条件表: label|planning_mode|coarse_plan_samples|fine_plan_samples|coarse_select_by_fine_fraction
CONDS=(
  "ts_base|ompl_two_stage|1|1|false"
  "ts_f5|ompl_two_stage|1|5|false"
  "ts_cf|ompl_two_stage|5|5|false"
  "hy_base|hybrid|1|1|false"
  "hy_imp|hybrid|5|1|true"
  "os_imp|ompl_direct|1|5|false"
  "hy_k5|hybrid|5|1|false"      # 対照: best-of-5 だが Cartesian先取りなし(travel最小選択)。hy_imp との差=先取り選択の寄与
  "os_base|ompl_direct|1|1|false" # 対照: direct 単発ベースライン。os_imp(fine=5) との差=best-of-K の direct への効果
)

do_one_run(){
  local rid="$1" pmode="$2" csamp="$3" fsamp="$4" csel="$5" noise="$6"; RUN_PIDS=()
  setsid ros2 run tf2_ros static_transform_publisher 0.0 0.83 0.0 0 0 0.7071068 0.7071068 world plant_base >/dev/null 2>&1 & RUN_PIDS+=($!)
  setsid ros2 run tf2_ros static_transform_publisher -0.14212 0.032125 0.63595 0.245305 -0.946771 0.031645 -0.206033 plant_base leaf_target >/dev/null 2>&1 & RUN_PIDS+=($!)
  setsid ros2 run tf2_ros static_transform_publisher 0 0 0.07 0 0 0 1 leaf_target leaf_target_shot >/dev/null 2>&1 & RUN_PIDS+=($!)
  setsid ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 leaf_target_shot leaf_target_view >/dev/null 2>&1 & RUN_PIDS+=($!)
  setsid ros2 launch ur_slam_bringup ur5e_gazebo.launch.py >/tmp/sweep_gazebo.log 2>&1 & RUN_PIDS+=($!)
  timeout 60 ros2 topic echo /clock --once >/dev/null 2>&1 || true; sleep 15
  setsid ros2 launch ur_slam_bringup ur5e_moveit.launch.py >/tmp/sweep_moveit.log 2>&1 & RUN_PIDS+=($!); sleep 18
  timeout 30 python3 /home/fujino/ur5e_sim/scripts/set_floor_z0_acm.py >/dev/null 2>&1 || true; sleep 2
  # shellcheck disable=SC2046
  setsid ros2 run ur_slam_tools depth_image_noiser.py --ros-args -p use_sim_time:=true $(noise_args "$noise") >/tmp/sweep_noiser.log 2>&1 & RUN_PIDS+=($!); sleep 3
  setsid ros2 launch ur_slam_bringup ur5e_slam.launch.py >/tmp/sweep_slam.log 2>&1 & RUN_PIDS+=($!); sleep 20
  setsid ros2 run ur_slam_tools cloud_gate.py --ros-args -p use_sim_time:=true >/tmp/sweep_gate.log 2>&1 & RUN_PIDS+=($!); sleep 5
  # arc_sweep に上限(90s)。稀にコントローラが結果を返さず無限待ちになるため timeout で打ち切る。
  timeout 90 ros2 run ur_slam_tools arc_sweep_jointtraj.py --ros-args -p use_sim_time:=true >"/tmp/sweep_arc.log" 2>&1 || true
  # timeout-kill 時は gate が ON のまま残るので、leaf5 前に明示的に OFF(=地図凍結)。
  timeout 10 ros2 service call /set_cloud_gate std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
  local t0=$SECONDS
  timeout 300 ros2 run ur_slam_tools coarse_to_fine_go_to_leaf5 --ros-args \
    -p use_sim_time:=true -p world_frame:=world -p ee_link:=tool0 \
    -p camera_frame:=camera_color_optical_frame -p leaf_center_frame:=leaf_target \
    -p fine_goal_frame:=leaf_target_shot -p view_goal_frame:=leaf_target_view -p tf_timeout_sec:=10.0 \
    -p pre_back_m:=0.20 -p pre_down_m:=0.20 -p coarse_max_tries:=5 -p coarse_retry_sleep_sec:=0.2 \
    -p coarse_planning_time:=15.0 -p fine_planning_time:=10.0 -p view_planning_time:=5.0 \
    -p coarse_vel_scale:=0.05 -p coarse_acc_scale:=0.05 -p fine_vel_scale:=0.05 -p fine_acc_scale:=0.05 \
    -p view_vel_scale:=0.05 -p view_acc_scale:=0.05 \
    -p planning_mode:="$pmode" \
    -p coarse_plan_samples:="$csamp" -p fine_plan_samples:="$fsamp" -p coarse_select_by_fine_fraction:="$csel" \
    -p coarse_fine_eval_samples:=5 \
    -p fine_orient_mode:=blend -p fine_orient_blend_alpha:=0.7 \
    -p fine_cartesian_eef_step:=0.002 -p fine_cartesian_jump_threshold:=0.0 \
    -p fine_cartesian_min_fraction:=0.60 -p fine_cartesian_avoid_collisions:=true \
    -p "fine_cartesian_eef_step_candidates:=[0.002, 0.005, 0.01]" \
    -p state_sync_sleep_ms:=300 -p p0_warn_rad:=0.02 \
    -p csv_enable:=true -p csv_flush_each_row:=true -p csv_path:="$CSV" -p csv_run_id:="$rid" \
    >"/tmp/sweep_leaf5_${rid}.log" 2>&1
  local le=$?; local wall=$((SECONDS-t0))
  log "[$rid] exit=$le wall=${wall}s"
  echo "$rid $le $wall" >> "$ROWS"
  kill_run; sleep "$SETTLE"
}

START=$SECONDS; N=0; TOTAL=$(( ${#CONDS[@]} * 4 * TRIALS ))
rec "SWEEP START: ${#CONDS[@]}条件 × 4ノイズ × ${TRIALS}試行 = ${TOTAL}"
for c in "${CONDS[@]}"; do
  IFS='|' read -r label pmode csamp fsamp csel <<< "$c"
  for noise in clean weak medium strong; do
    rec ""; rec "## BLOCK cond=$label noise=$noise  ($(date '+%H:%M'))"
    for i in $(seq 1 "$TRIALS"); do
      RID=$(printf "%s_%s_%02d" "$label" "$noise" "$i")
      if grep -qE "^${RID} " "$ROWS" 2>/dev/null; then
        N=$((N+1)); log "[$RID] skip (already done)"; continue
      fi
      do_one_run "$RID" "$pmode" "$csamp" "$fsamp" "$csel" "$noise"
      N=$((N+1)); log "progress: $N/$TOTAL  (elapsed $(( (SECONDS-START)/60 ))min)"
    done
  done
done

rec ""; rec "================ SWEEP SUMMARY ================"
python3 - <<'PY' 2>/dev/null | tee -a /tmp/run_sweep_result.txt
import re
rows=[l.split() for l in open('/tmp/run_sweep_rows.txt') if l.strip()]
from collections import defaultdict
agg=defaultdict(lambda:[0,0])  # cond_noise -> [ok, total]
for rid,le,wall in rows:
    m=re.match(r'(.+)_(clean|weak|medium|strong)_\d+', rid)
    if not m: continue
    key=f"{m.group(1)}_{m.group(2)}"
    agg[key][1]+=1
    if le=='0': agg[key][0]+=1
for k in sorted(agg):
    ok,tot=agg[k]; print(f"  {k:24} success {ok}/{tot}")
PY
rec "================ END ================"; log "all done"
