$ErrorActionPreference = "Stop"

$rootDir = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location -LiteralPath $rootDir

$runner = Join-Path $rootDir "run.py"

if (Get-Command py -ErrorAction SilentlyContinue) {
    & py -3 $runner
    exit $LASTEXITCODE
}

if (Get-Command python -ErrorAction SilentlyContinue) {
    & python $runner
    exit $LASTEXITCODE
}

Write-Error "Python launcher not found. Please install Python 3 first."
exit 1
