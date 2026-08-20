#!/bin/bash
# -------------------------------------------------------------------
# SDW Runner — Stops background service, runs main.py
# -------------------------------------------------------------------

# 🛠️ AUTO-CLEAN: Kill any leftover Python processes to prevent port/hardware conflicts
echo "🧹 Cleaning up zombie processes..."
sudo pkill -9 python 2>/dev/null
sleep 0.5

echo "🛑 Stopping background rbethercat service..."
sudo systemctl stop rbethercat.service

echo "✅ Environment clean. Starting SDW..."
echo "------------------------------------------------------------"

# Get the directory where the script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# Run with sudo (required for EtherCAT raw sockets)
sudo /home/pi/Control_Loader/venv/bin/python "$SCRIPT_DIR/main.py"


echo "------------------------------------------------------------"
echo "⏸️ Program exited."
echo ""
echo "🔄 Restart background service? (y/n)"
read answer
if [ "$answer" == "y" ]; then
    echo "Starting service..."
    sudo systemctl start rbethercat.service
    echo "Service running in background!"
fi
