# sync_pi.ps1
# Two-way sync for SDW

$PI_IP = "192.168.1.157"
$PI_USER = "pi"
$PI_PATH = "/home/pi/SDW"

function Push-To-Pi {
    Write-Host ">>> Pushing Code to Pi..." -ForegroundColor Cyan
    
    # Files to sync
    $files = @("main.py", "settings.json", "position_calibration.json", "run_master.sh", "calibrate_system.py", "tune_system.py", "test_impedance.py")
    foreach ($f in $files) {
        if (Test-Path $f) {
            Write-Host " Syncing $f..."
            scp $f "${PI_USER}@${PI_IP}:`"$PI_PATH/`""
        }
    }
    
    # Sync folders
    Write-Host " Syncing src/ folder..."
    scp src/*.py "${PI_USER}@${PI_IP}:`"$PI_PATH/src/`""
    
    Write-Host " Syncing UI assets..."
    scp static/*.css static/*.js "${PI_USER}@${PI_IP}:`"$PI_PATH/static/`""
    scp templates/*.html "${PI_USER}@${PI_IP}:`"$PI_PATH/templates/`""
    
    # Permissions
    ssh "${PI_USER}@${PI_IP}" "chmod +x '$PI_PATH/run_master.sh'"
    
    Write-Host ">>> DONE: Windows -> Pi" -ForegroundColor Green
}

function Pull-From-Pi {
    Write-Host ">>> Pulling Settings and Calibration from Pi..." -ForegroundColor Yellow
    
    # We mainly want to sync back the things that change in the UI
    $toPull = @("settings.json", "position_calibration.json")
    foreach ($f in $toPull) {
        Write-Host " Pulling $f..."
        scp "${PI_USER}@${PI_IP}:`"$PI_PATH/$f`"" "."
    }
    
    Write-Host ">>> DONE: Pi -> Windows" -ForegroundColor Green
}

# Execution logic
$mode = $args[0]

if ($mode -eq "pull") {
    Pull-From-Pi
} elseif ($mode -eq "push") {
    Push-To-Pi
} else {
    Write-Host "Usage:"
    Write-Host "  .\sync_pi.ps1 push   -  Sync code from Windows to Pi"
    Write-Host "  .\sync_pi.ps1 pull   -  Sync settings/calibration from Pi to Windows"
    Write-Host "--------------------------------------------------------"
    Write-Host "To 'always sync', run 'push' after editing code,"
    Write-Host "and run 'pull' after making changes in the Web Dashboard."
}
