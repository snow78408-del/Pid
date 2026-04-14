$ErrorActionPreference = "Stop"

$envDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$venvDir = Join-Path $envDir ".venv"
$pyExe = Join-Path $venvDir "Scripts\python.exe"
$reqFile = Join-Path $envDir "requirements.txt"

if (!(Test-Path $venvDir)) {
    Write-Host "[1/3] Creating virtual environment at $venvDir"
    python -m venv $venvDir
} else {
    Write-Host "[1/3] Virtual environment already exists: $venvDir"
}

Write-Host "[2/3] Upgrading pip"
& $pyExe -m pip install --upgrade pip

Write-Host "[3/3] Installing dependencies from requirements.txt"
& $pyExe -m pip install -r $reqFile

Write-Host "Done. Start the app with: .\start.ps1"
