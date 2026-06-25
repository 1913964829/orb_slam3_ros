#!/usr/bin/env bash
set -euo pipefail

repo=/home/orbslam3_ws/src/orb_slam3_ros
data_root=${TUM_DATA_ROOT:-/home/orbslam3_regression_data}
results=${TUM_RESULTS_ROOT:-/home/orbslam3_regression_results}
runs=${TUM_RUNS:-3}
sequences=${TUM_SEQUENCES:-rgbd_dataset_freiburg1_xyz:TUM1.yaml}
association_file=${TUM_ASSOCIATION_FILE:-associations_regression.txt}
binary="$repo/orb_slam3/Examples/RGB-D/rgbd_tum_regression"
vocabulary="$repo/orb_slam3/Vocabulary/ORBvoc.txt.bin"
time_command=()
if [[ -x /usr/bin/time ]]; then
  time_command=(/usr/bin/time -v)
fi

test -x "$binary"
test -f "$vocabulary"
if pgrep -f '[/]orb_slam3_ros/ros_rgbd' >/dev/null; then
  echo "ROS ORB-SLAM3 is running; stop it before native regression." >&2
  exit 1
fi

mkdir -p "$results"
git -C "$repo" rev-parse HEAD > "$results/git_commit.txt"

run_one() {
  sequence_name=$1
  config=$2
  mode=$3
  run_number=$4
  dataset="$data_root/$sequence_name"
  output="$results/$sequence_name/${mode}_run${run_number}"

  test -f "$dataset/$association_file"
  test -f "$dataset/groundtruth.txt"
  rm -rf -- "$output"
  mkdir -p "$output"

  if [[ "$mode" == gpu ]]; then
    opencl=true
  else
    opencl=false
  fi

  echo "Running $sequence_name $mode run $run_number"
  (
    cd "$output"
    env \
      ORB_SLAM3_OPENCL="$opencl" \
      OMP_NUM_THREADS=4 \
      taskset -c 4-7 \
      "${time_command[@]}" \
      "$binary" \
      "$vocabulary" \
      "$repo/config/RGB-D/$config" \
      "$dataset" \
      "$dataset/$association_file" \
      "$output"
  ) >"$output/run.log" 2>"$output/time.log"

  python3 "$repo/tools/tum_evaluate.py" \
    "$dataset/groundtruth.txt" \
    "$output/CameraTrajectory.txt" \
    "$output/evaluation.json" \
    >"$output/evaluation.log"
}

for sequence_and_config in $sequences
do
  sequence_name=${sequence_and_config%%:*}
  config=${sequence_and_config#*:}

  for run_number in $(seq 1 "$runs"); do
    if (( run_number % 2 == 1 )); then
      run_one "$sequence_name" "$config" cpu "$run_number"
      sleep 3
      run_one "$sequence_name" "$config" gpu "$run_number"
    else
      run_one "$sequence_name" "$config" gpu "$run_number"
      sleep 3
      run_one "$sequence_name" "$config" cpu "$run_number"
    fi
    sleep 3
  done
done

python3 "$repo/tools/summarize_tum_regression.py" \
  "$results" \
  "$results/summary.json"
