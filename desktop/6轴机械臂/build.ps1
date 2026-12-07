$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
# Preserve settings and teach points saved by the deployed GUI before rebuilding.
$buildDeployedConfig = Join-Path $PSScriptRoot 'dist/ArmConsole/config'
if (Test-Path -LiteralPath $buildDeployedConfig) {
    New-Item -ItemType Directory -Force -Path 'work/deployment-backup','config' | Out-Null
    foreach ($buildSetting in Get-ChildItem -LiteralPath $buildDeployedConfig -File -Filter '*.json') {
        Copy-Item -LiteralPath $buildSetting.FullName -Destination (Join-Path 'work/deployment-backup' $buildSetting.Name) -Force
        if ($buildSetting.Name -ne 'robot.json') {
            Copy-Item -LiteralPath $buildSetting.FullName -Destination (Join-Path 'config' $buildSetting.Name) -Force
        }
    }
}
$buildPython = (Get-Command python -ErrorAction Stop).Source
& $buildPython -m unittest discover -s tests -v
if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
$buildOriginalPath = $env:PATH
try {
    # Avoid capturing unrelated ICU/OpenSSL DLLs from tools on the host PATH.
    # Qt uses the Windows ICU API; Poppler's version-suffixed ICU is incompatible.
    $buildPythonDir = Split-Path -Parent $buildPython
    $env:PATH = "$buildPythonDir;$buildPythonDir\Scripts;$env:SystemRoot\System32;$env:SystemRoot"
    & $buildPython -m PyInstaller --noconfirm --clean --windowed --onedir --name ArmConsole --distpath dist --workpath work/build main.py
    if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
} finally {
    $env:PATH = $buildOriginalPath
}
New-Item -ItemType Directory -Force -Path 'dist/ArmConsole/config' | Out-Null
Copy-Item -LiteralPath 'config/robot.json' -Destination 'dist/ArmConsole/config/robot.json'
Get-ChildItem -LiteralPath 'config' -File -Filter '*.json' | ForEach-Object {
    Copy-Item -LiteralPath $_.FullName -Destination (Join-Path 'dist/ArmConsole/config' $_.Name) -Force
}
Copy-Item -LiteralPath 'README.md' -Destination 'dist/ArmConsole/README.md'
Copy-Item -LiteralPath 'docs' -Destination 'dist/ArmConsole/docs' -Recurse -Force
Write-Output 'Build ready: dist/ArmConsole/ArmConsole.exe'
