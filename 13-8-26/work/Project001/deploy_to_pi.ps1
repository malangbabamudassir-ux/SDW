# Deployment script for SDW to Raspberry Pi
# Uses standard OpenSSH (ssh/scp) available on Windows
$PI_IP = "192.168.1.157"
$PI_USER = "pi"
$PI_PATH = "/home/pi/SDW"

Write-Host ""
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host " DEPLOYING SDW TO RASPBERRY PI ($PI_IP)" -ForegroundColor Cyan
Write-Host " Target: $PI_PATH" -ForegroundColor Cyan  
Write-Host "============================================================" -ForegroundColor Cyan
Write-Host ""

# Step 1: Create directory structure on Pi
Write-Host "[1/5] Creating directory structure..." -ForegroundColor Yellow
ssh -o StrictHostKeyChecking=no $PI_USER@$PI_IP "mkdir -p '$PI_PATH/src' '$PI_PATH/static' '$PI_PATH/templates'"

# Step 2: Sync main files
Write-Host "[2/5] Syncing main files..." -ForegroundColor Yellow
$mainFiles = @("main.py", "run_master.sh", "settings.json", "position_calibration.json", "calibrate_system.py", "tune_system.py", "test_impedance.py")
$existingFiles = @()
foreach ($f in $mainFiles) {
    if (Test-Path $f) {
        $existingFiles += $f
        Write-Host "  -> $f"
    }
}
if ($existingFiles.Count -gt 0) {
    scp -o StrictHostKeyChecking=no $existingFiles "${PI_USER}@${PI_IP}:`"$PI_PATH/`""
}

# Step 3: Sync src modules
Write-Host "[3/5] Syncing src modules..." -ForegroundColor Yellow
$srcFiles = Get-ChildItem src\*.py | ForEach-Object { 
    Write-Host "  -> src/$($_.Name)"
    $_.FullName 
}
if ($srcFiles) {
    scp -o StrictHostKeyChecking=no $srcFiles "${PI_USER}@${PI_IP}:`"$PI_PATH/src/`""
}

# Step 4: Sync UI assets
Write-Host "[4/5] Syncing UI assets..." -ForegroundColor Yellow
$staticFiles = Get-ChildItem static\* | ForEach-Object {
    Write-Host "  -> static/$($_.Name)"
    $_.FullName
}
if ($staticFiles) {
    scp -o StrictHostKeyChecking=no $staticFiles "${PI_USER}@${PI_IP}:`"$PI_PATH/static/`""
}

$templateFiles = Get-ChildItem templates\* | ForEach-Object {
    Write-Host "  -> templates/$($_.Name)"
    $_.FullName
}
if ($templateFiles) {
    scp -o StrictHostKeyChecking=no $templateFiles "${PI_USER}@${PI_IP}:`"$PI_PATH/templates/`""
}

# Step 5: Set permissions
Write-Host "[5/5] Setting permissions..." -ForegroundColor Yellow
ssh -o StrictHostKeyChecking=no $PI_USER@$PI_IP "chmod +x '$PI_PATH/run_master.sh'"

Write-Host ""
Write-Host "============================================================" -ForegroundColor Green
Write-Host " DEPLOYMENT SUCCESSFUL!" -ForegroundColor Green
Write-Host " SSH into Pi and run:" -ForegroundColor Green
Write-Host "   cd `"$PI_PATH`" && ./run_master.sh" -ForegroundColor White
Write-Host "============================================================" -ForegroundColor Green
Write-Host ""
