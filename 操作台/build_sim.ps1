$ErrorActionPreference = 'Stop'
$lab = Split-Path -Parent $PSScriptRoot
$jog = Join-Path $lab '键盘点动'
$framework = Join-Path (Split-Path -Parent $lab) '第二次实验/成功版第11周实验代码框架/第11周实验代码框架'
$compiler = (Get-Command g++ -CommandType Application -ErrorAction Stop).Source
$binary = Join-Path $PSScriptRoot 'panel_sim.exe'
$leaf = 'panel_build_' + [guid]::NewGuid().ToString('N') + '.exe'
$tmp = Join-Path $PSScriptRoot $leaf
Push-Location $PSScriptRoot
try {
    & $compiler -std=c++11 -O2 -s -static -DPANEL_SIM_ONLY "-I$jog" -isystem $framework 'panel_engine.cpp' (Join-Path $jog 'cartesian.cpp') (Join-Path $framework 'axis.cpp') (Join-Path $framework 'general_6s.cpp') -pthread -o $leaf
    if ($LASTEXITCODE -ne 0) { throw 'Simulation build failed.' }
    Move-Item -Force -LiteralPath $tmp -Destination $binary
    Write-Output $binary
} finally {
    if (Test-Path -LiteralPath $tmp) { Remove-Item -LiteralPath $tmp }
    Pop-Location
}
