# Stop the entire UAV Mission Planner stack (Docker PX4/ROS2 + FastAPI + React)
Write-Host "[1/2] Stopping Docker container (uav_px4_ros2)..." -ForegroundColor Cyan
docker compose down

Write-Host "[2/2] Stopping uvicorn and Vite (node) processes..." -ForegroundColor Cyan
Get-Process -Name "uvicorn", "node" -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue

Write-Host "All services stopped." -ForegroundColor Green
