@echo off
REM ═══════════════════════════════════════════════════════
REM  SDW — Deploy to Raspberry Pi
REM  Deploys to /home/pi/SDW
REM ═══════════════════════════════════════════════════════

set PI_IP=192.168.1.157
set PI_USER=pi
set PI_PATH=/home/pi/SDW

echo ============================================================
echo  DEPLOYING SDW TO RASPBERRY PI (%PI_IP%)
echo  Target: %PI_PATH%
echo ============================================================

:: Create directory structure
echo [1/5] Creating directory structure...
ssh %PI_USER%@%PI_IP% "mkdir -p '%PI_PATH%/src' '%PI_PATH%/static' '%PI_PATH%/templates'"

:: Sync main files
echo [2/5] Syncing main files...
scp main.py run_master.sh settings.json position_calibration.json calibrate_system.py tune_system.py test_impedance.py "%PI_USER%@%PI_IP%:%PI_PATH%/"

:: Sync all local src modules (including drivers)
echo [3/5] Syncing local src modules...
scp src\*.py "%PI_USER%@%PI_IP%:%PI_PATH%/src/"

:: Sync static + templates
echo [4/5] Syncing UI assets...
scp static\*.css static\*.js "%PI_USER%@%PI_IP%:%PI_PATH%/static/"
scp templates\*.html "%PI_USER%@%PI_IP%:%PI_PATH%/templates/"

:: Make run script executable
ssh %PI_USER%@%PI_IP% "chmod +x '%PI_PATH%/run_master.sh'"

echo ============================================================
echo  DEPLOYMENT SUCCESSFUL!
echo  SSH into Pi and run:
echo    cd "%PI_PATH%" ^&^& ./run_master.sh
echo ============================================================
