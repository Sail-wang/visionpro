# 下载 ROS2 common_interfaces 的 .idl 到 idl/upstream（固定 commit，保留许可头）。
# 用法：powershell -ExecutionPolicy Bypass -File tools/fetch_idl.ps1 [-Commit <sha>]
param(
    [string]$Commit = "ros2",
    [string]$Dest = "$PSScriptRoot/../idl/upstream"
)

$ErrorActionPreference = "Stop"
$files = @(
    "builtin_interfaces/msg/Time.idl",
    "std_msgs/msg/Header.idl",
    "sensor_msgs/msg/Image.idl",
    "sensor_msgs/msg/CameraInfo.idl",
    "sensor_msgs/msg/RegionOfInterest.idl",
    "sensor_msgs/msg/Imu.idl",
    "nav_msgs/msg/Odometry.idl",
    "geometry_msgs/msg/Pose.idl",
    "geometry_msgs/msg/PoseWithCovariance.idl",
    "geometry_msgs/msg/PoseWithCovarianceStamped.idl",
    "geometry_msgs/msg/Quaternion.idl",
    "geometry_msgs/msg/Vector3.idl",
    "geometry_msgs/msg/TransformStamped.idl"
)

$base = "https://raw.githubusercontent.com/ros2/common_interfaces/$Commit"
foreach ($f in $files) {
    $out = Join-Path $Dest $f
    New-Item -ItemType Directory -Force (Split-Path $out -Parent) | Out-Null
    Invoke-WebRequest -Uri "$base/$f" -OutFile $out
    Write-Host "fetched $f"
}
Write-Host "done -> $Dest"
