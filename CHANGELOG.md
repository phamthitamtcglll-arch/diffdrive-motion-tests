# Changelog

## Unreleased

- Score synchronized ROS 2 odometry directly from MCAP or SQLite3 bag directories with `motioncheck bag`. Export paired CSVs without overwriting files. Optional dependencies only.
- Add a native ROS 2 MCAP replay check against the live Gazebo scores.
- Đọc bản ghi ROS 2 trên máy không cài ROS, chọn hai topic và mốc thời gian để chấm lại chuyển động.

## 0.1.0 · 2026-12-14

First public release. The Python CLI generates synthetic traces, scores paired CSV observations and compares peaks across repeated experiments. The headless ROS 2 Jazzy / Gazebo Harmonic fixture covers straight, reverse, spin and arc motion. CI runs five fresh simulation trials and preserves per-case reports and a summary.

The fixture uses a centered 4 mm contact strip after a full-width wheel produced large yaw errors on turns. The motion and drift thresholds are unchanged. See the README for the original failed experiment and model limitations.

Bản đầu tiên hỗ trợ chấm CSV, kiểm tra bốn chuyển động và đo độ biến thiên qua nhiều lần khởi động mô phỏng. Chưa kiểm chứng trên robot thật.
