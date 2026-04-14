$ErrorActionPreference = "Stop"

$envDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$venvDir = Join-Path $envDir ".venv"
$pyExe = Join-Path $venvDir "Scripts\python.exe"
$entry = Join-Path $envDir "run_pid_feedback_system.py"

if (!(Test-Path $pyExe)) {
    Write-Error "Virtual environment not found. Run .\setup_env.ps1 first."
    exit 1
}

& $pyExe $entry
