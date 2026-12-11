# Start the C++20 Onboard UAV Mission Planner + React GCS Dashboard
$ErrorActionPreference = "Stop"

Write-Host "[1/3] Starting PX4 SITL + Gazebo + ROS 2 container..." -ForegroundColor Cyan
docker compose up -d

Write-Host "[2/3] Rebuilding & restarting C++20 uav_onboard server (:8000)..." -ForegroundColor Cyan
docker exec uav_px4_ros2 bash -c "cmake -S /onboard_cpp -B /onboard_cpp/build && cmake --build /onboard_cpp/build -j && pkill -x uav_onboard || true"
docker exec -d uav_px4_ros2 bash -c "/onboard_cpp/build/uav_onboard"

Write-Host "[3/3] Starting React GCS dashboard (http://localhost:5173)..." -ForegroundColor Cyan
Start-Process powershell -ArgumentList "-NoExit", "-Command", "cd '$PSScriptRoot\frontend'; npm run dev"

Write-Host "Stack launched! Open http://localhost:5173 in your browser." -ForegroundColor Green
