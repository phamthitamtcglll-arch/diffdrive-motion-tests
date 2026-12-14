# diffdrive-motion-tests

Did the robot follow the command? Did wheel odometry describe what actually moved? Test both questions over the **whole trajectory**. The CLI scores synchronized CSVs using the Python standard library. The separate headless experiment runs a small, original SDF cart through ROS 2 and Gazebo Sim.

[Try the four ROS 2 checks in Colab](https://colab.research.google.com/github/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb) · [Notebook source](https://github.com/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb)

*Chạy thử cả bốn công cụ bằng dữ liệu mẫu, không cần cài ROS.*

## Chạy nhanh · Tiếng Việt

Trong thư mục repo, dùng môi trường ảo Python 3.10 trở lên. Hai thư mục đầu ra phải chưa tồn tại. Đây là dữ liệu toán học tự tạo để kiểm tra bộ chấm điểm. Lệnh cuối cố ý tạo lỗi trôi odometry 0,12 m và phải trả mã 1.

```sh
python -m pip install .
motioncheck demo reports/ideal
motioncheck check arc reports/ideal/arc.csv
motioncheck demo reports/bias --fault
motioncheck check straight reports/bias/straight.csv
```

Để chạy mô phỏng vật lý, dùng môi trường Ubuntu riêng theo mục bên dưới rồi gọi `bash sim/run.sh`. Mỗi ca kéo dài 3 giây mô phỏng. Đọc `motion_m` để biết độ lệch đường đi so với lệnh và `drift_m` để biết sai lệch odometry so với vị trí trong thế giới mô phỏng. Hai chỉ số góc tương ứng tính bằng radian.

## Quickstart · English

Use a Python 3.10+ virtual environment in this checkout. Choose a fresh output path. This demo only exercises the scorer with ideal synthetic data.

```sh
python -m pip install .
motioncheck demo reports/synthetic
motioncheck check spin reports/synthetic/spin.csv
python -m unittest discover -s tests -v
```

Use `motioncheck demo reports/fault --fault` for a constant 0.04 m/s bias on the odometry X channel. Expect `motioncheck check reverse reports/fault/reverse.csv` to fail on drift alone. The generator uses the same ideal equations as the scorer. Separate tests check numeric endpoints, unexpected stops, transient errors, rotations and angle wrap.

## ROS 2 bags · Chấm bản ghi có sẵn

Trên nhánh `main`, cài thêm gói đọc bag. Máy chấm không cần chạy ROS. Chỉ dùng bản ghi đáng tin cậy. Chọn hai topic Odometry khác nhau, một từ bánh xe và một từ phép đo tham chiếu độc lập. Ví dụ dưới áp dụng cho ca chạy thẳng 0,20 m/s trong 3 giây. Nếu bản ghi có đoạn chờ, dùng `--start-ns` với thời gian tuyệt đối của thông điệp tham chiếu khi bắt đầu chạy.

```sh
python -m pip install ".[bag]"
motioncheck bag straight recordings/straight-bag --odom /bench/wheels --truth /bench/truth --export paired.csv
motioncheck check straight paired.csv
```

The bag reader is available from source after v0.1.0. It uses the optional [rosbags](https://ternaris.gitlab.io/rosbags/topics/rosbag2.html) library. Supply a trusted ROS 2 directory with `metadata.yaml`, CDR-encoded `nav_msgs/msg/Odometry` and MCAP or SQLite3 storage. The default topics match the simulation. Use the command profile in the table below. The tool does not infer commands, transform frames or compensate clock offsets.

Pair messages once in increasing header timestamp order within 10 ms. The first matched reference sample sets time zero. With `--start-ns`, this must be at or up to 50 ms after that absolute reference stamp. Scoring stops at the first pair at or beyond 3 s, subject to the same duration and gap limits as CSV. Reject frame changes, non-monotone times, invalid quaternions and missing or identical topics. `--export` requires a new file and also works on out-of-tolerance traces. For the offline format tests run `python -m unittest discover -s tests -p test_bag.py -v`.

To generate a real bag from the included isolated Gazebo experiment, install the ROS dependencies below plus `ros-jazzy-rosbag2-py` and `ros-jazzy-rosbag2-storage-mcap`. From the sourced environment, install the bag extra and run the following with a fresh output directory.

```bash
MOTIONCHECK_BAGS=1 bash sim/run.sh recordings
motioncheck bag arc recordings/arc-bag
```

This records paired messages during each commanded case, excluding warm-up. CI replays each MCAP through the installed CLI and compares the full JSON score with the online CSV result. Only simulated bag inputs from the first trial are included alongside the CSV reports in the CI artifact.

## ROS 2 + Gazebo · Mô phỏng vật lý

Target environment is an isolated Ubuntu 24.04 instance with [ROS 2 Jazzy and Gazebo Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/). Use ROS apt sources and ROS base as in the `ros:jazzy-ros-base` container. Run these commands from the repo root with no other robot or ROS nodes attached. The benchmark sends velocity commands. Use a dedicated simulation environment only.

```bash
sudo apt-get update
sudo apt-get install -y python3-venv ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-tools-vendor ros-jazzy-nav-msgs
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install .
bash sim/run.sh
```

Omit sudo as root. The runner selects a local ROS domain and Gazebo partition, starts a headless physics server and [ros_gz_bridge](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge), then prints a unique report directory. Open its CSV and JSON files or replay one with `motioncheck check arc /path/to/arc.csv`. On timeout check the two logs for missing plugins or topic discovery. CI has separate synthetic and simulation jobs. Only the simulation job produces physics traces, kept as an artifact for seven days when available. The image tag and apt packages can change. See the CI log for installed Gazebo package versions.

### Độ lặp lại / Repeatability

Chạy từ thư mục gốc sau khi chuẩn bị môi trường ở trên. Lệnh sau khởi động mới Gazebo và bridge cho mỗi lượt. Chọn thư mục chưa tồn tại. Một ca trượt ở bất kỳ lượt nào cũng làm cả đợt trượt.

```bash
bash sim/repeat.sh 5 trials
motioncheck summarize trials/trial-{1..5}
```

Run 2–100 fresh trials in a new directory relative to the repository root, or use an absolute path. The second command replays the five sets of CSVs offline in Bash. With Python alone, supply the trial directories individually in the desired order. For the release data, extract the archive and run the following in its root:

```sh
motioncheck summarize trial-1 trial-2 trial-3 trial-4 trial-5
```

`summary.json` reports min, mean, max and sample standard deviation (denominator n−1) of **per-trial peak errors** for each case, with the first worst trial numbered from 1. Every trial must have all four valid CSVs. A missing or invalid trace returns 2, and any threshold violation returns 1 even if the mean passes. Use independent captures. The CLI checks distinct directory paths but cannot detect copied data. Five trials describe short-run variation on one runner, not variability across hardware or simulator versions.

See [changes](CHANGELOG.md) and [report a problem](https://github.com/phamthitamtcglll-arch/diffdrive-motion-tests/issues/new/choose).

### Protocol

The cart has two 0.08 m wheels spaced 0.40 m apart, two low-friction skid contacts, and a 1 ms physics step. No downloads of world assets are needed. A Twist on `/bench/cmd_vel` drives [DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html). It reports wheel odometry on `/bench/wheels`. A separate [OdometryPublisher](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html) measures the model pose on `/bench/truth`. Both use 50 Hz. Pair messages in order within 10 ms using simulation stamps. Allow 1 s at zero command before each case. The cases run consecutively with a fresh local origin each time.

| Case | v (m/s) | ω (rad/s) | Ideal local endpoint after 3 s (x m, y m, yaw rad) |
|---|---:|---:|---|
| straight | 0.20 | 0 | 0.60, 0, 0 |
| reverse | -0.15 | 0 | -0.45, 0, 0 |
| spin | 0 | 0.60 | 0, 0, 1.80 |
| arc | 0.18 | 0.40 | 0.4194, 0.2869, 1.20 |

### Contact geometry regression

The wheel inertia represents the full 40 mm width. Each collision uses a centered 4 mm contact strip to approximate the ideal differential-drive contact line. A contact at either edge then changes the effective track by at most 4 mm. This is a simplified benchmark, not a tire model.

In the [first simulation](https://github.com/phamthitamtcglll-arch/diffdrive-motion-tests/actions/runs/49158698658) with full-width cylindrical contacts, the spin ended at 1.992 rad for a 1.800 rad target. Wheel odometry gave 1.799 rad. The steady yaw rate of about 0.667 rad/s implies a 0.36 m effective track at the commanded wheel speeds, consistent with contact at the inner edges. The recorder does not measure contact locations. To investigate, set both cylinder lengths back to 0.04 in a scratch copy and compare the spin and arc reports under the same limits. Results can vary by solver.

### Bring your own trace

One case per UTF-8 CSV, SI units, X forward, Y left, positive yaw counterclockwise. Use this exact header.

```csv
t,odom_x,odom_y,odom_yaw,truth_x,truth_y,truth_yaw
```

Start at zero seconds, strictly increasing with gaps ≤100 ms. End at 3 s ±50 ms. Provide an independent reference pose at the same physical point as the odometry. The scorer expresses each stream relative to its own first pose. It cannot detect an initial global offset. It computes the Euclidean position error and wrapped absolute yaw error at each sample. Straight reference is x = vt. For turns, x = (v/ω) sin(ωt), y = (v/ω)(1 − cos(ωt)), yaw = ωt.

| Peak over all samples | Position | Yaw |
|---|---:|---:|
| Simulator pose vs commanded path (`motion`) | 0.060 m | 0.12 rad |
| Wheel odometry vs simulator pose (`drift`) | 0.045 m | 0.10 rad |

These are fixture-specific regression limits, not hardware specifications. JSON includes peaks and the corresponding timestamps. Exit codes are 0 for pass, 1 for exceeded limits and 2 for invalid input. Use [evo](https://github.com/MichaelGrupp/evo) for more general trajectory evaluation. This suite focuses on command response and odometry consistency for four maneuvers.

MIT covers the original source, tests, documentation and SDF world. ROS, Gazebo and the bridge are separate dependencies with their own licenses. See [contributing](CONTRIBUTING.md).
