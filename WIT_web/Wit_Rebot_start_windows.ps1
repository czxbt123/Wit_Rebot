$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $projectDir
python -m uvicorn app:app --host 127.0.0.1 --port 8088

