#!/bin/bash
# scripts/deploy_to_jetson.sh - Production deployment to Jetson Orin

#!/bin/bash
set -e

JETSON_IP="${1:?Usage: $0 <jetson_ip>}"
JETSON_USER="slam_user"

echo "Deploying SLAM Perception to Jetson Orin at $JETSON_IP..."

# ====================================================================
# STEP 1: SSH KEY SETUP (Passwordless deployment)
# ====================================================================

echo "[1/6] Setting up SSH keys..."
ssh-keygen -t ed25519 -f ~/.ssh/jetson_id_ed25519 -N "" 2>/dev/null || true
ssh-copy-id -i ~/.ssh/jetson_id_ed25519.pub $JETSON_USER@$JETSON_IP

# ====================================================================
# STEP 2: SENSOR CONFIGURATION
# ====================================================================

echo "[2/6] Configuring sensors..."
ssh -i ~/.ssh/jetson_id_ed25519 $JETSON_USER@$JETSON_IP << 'EOF'
  # Run sensor calibration
  /opt/slam_perception/bin/slam_core --calibrate-sensors
EOF

# ====================================================================
# STEP 3: DOCKER IMAGE DEPLOYMENT
# ====================================================================

echo "[3/6] Deploying Docker image..."
docker save slam:latest | ssh -i ~/.ssh/jetson_id_ed25519 $JETSON_USER@$JETSON_IP \
  docker load

# ====================================================================
# STEP 4: SYSTEMD SERVICE SETUP (Auto-start, auto-recovery)
# ====================================================================

echo "[4/6] Setting up systemd service..."
ssh -i ~/.ssh/jetson_id_ed25519 $JETSON_USER@$JETSON_IP << 'EOF'
  sudo tee /etc/systemd/system/slam_perception.service > /dev/null << 'SYSTEMD'
[Unit]
Description=SLAM Perception Service (Military-Grade)
After=network.target

[Service]
Type=simple
User=slam_user
WorkingDirectory=/opt/slam_perception
ExecStart=/usr/bin/docker run --rm \
  --device /dev/ttyUSB0:/dev/lidar \
  --device /dev/ttyUSB1:/dev/imu \
  -v /data/logs:/data/logs \
  -v /data/maps:/data/maps \
  -e SLAM_MODE=realtime \
  slam:latest

Restart=always
RestartSec=10

# Resource limits
MemoryLimit=18G
CPUQuota=100%

# Watchdog
WatchdogSec=30

[Install]
WantedBy=multi-user.target
SYSTEMD

  sudo systemctl daemon-reload
  sudo systemctl enable slam_perception.service
  sudo systemctl start slam_perception.service
EOF

# ====================================================================
# STEP 5: HEALTH CHECK
# ====================================================================

echo "[5/6] Running health check..."
ssh -i ~/.ssh/jetson_id_ed25519 $JETSON_USER@$JETSON_IP \
  systemctl status slam_perception.service

# ====================================================================
# STEP 6: TELEMETRY VALIDATION
# ====================================================================

echo "[6/6] Validating telemetry output..."
ssh -i ~/.ssh/jetson_id_ed25519 $JETSON_USER@$JETSON_IP \
  tail -20 /data/logs/slam_perception.log

echo ""
echo "✅ Deployment complete!"
echo "Monitor logs: ssh $JETSON_USER@$JETSON_IP tail -f /data/logs/slam_perception.log"
