param([string]$Python = 'python')
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location -LiteralPath $root
& $Python -c 'import sys; assert sys.version_info[:2] == (3, 12), "Use CPython 3.12 x64"'
if ($LASTEXITCODE -ne 0) { throw 'CPython 3.12 is required; use -Python with its executable path.' }
if (-not (Test-Path -LiteralPath '.venv\Scripts\python.exe')) {
    & $Python -m venv '.venv'
    if ($LASTEXITCODE -ne 0) { throw 'Virtual environment creation failed.' }
}
$venvPython = Join-Path $root '.venv\Scripts\python.exe'
& $venvPython -m pip install --disable-pip-version-check -r 'simulation\requirements.txt'
if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed.' }
$config = Get-Content -Raw -LiteralPath 'simulation\config.json' | ConvertFrom-Json
$download = Join-Path $root '.local\downloads\DonkeySimWin-v25.10.06.zip'
New-Item -ItemType Directory -Path (Split-Path -Parent $download) -Force | Out-Null
if (-not (Test-Path -LiteralPath $download)) {
    Invoke-WebRequest -Uri $config.player_url -OutFile $download
}
$hash = (Get-FileHash -LiteralPath $download -Algorithm SHA256).Hash.ToLowerInvariant()
if ($hash -ne $config.player_sha256) { throw 'Player checksum mismatch. No player will be extracted.' }
$destination = Join-Path $root '.local\donkey'
if (-not (Test-Path -LiteralPath (Join-Path $destination 'DonkeySimWin\donkey_sim.exe'))) {
    Expand-Archive -LiteralPath $download -DestinationPath $destination
}
& $venvPython -m simulation.prepare
if ($LASTEXITCODE -ne 0) { throw 'Track preparation failed.' }
Write-Output 'Ready. Run: .\.venv\Scripts\python.exe -m simulation.smoke --show'
