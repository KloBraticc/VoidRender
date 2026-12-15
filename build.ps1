$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$build = if ($env:BUILD_DIR) { $env:BUILD_DIR } else { Join-Path $root 'build\win' }
cmake -S $root -B $build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
cmake --build $build --parallel
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$dest = Join-Path $root 'prebuilt\win-x64'
New-Item -ItemType Directory -Force $dest | Out-Null
Copy-Item (Join-Path $build 'voidrender.dll') (Join-Path $dest 'voidrender.dll') -Force
Write-Host "built $dest\voidrender.dll"
