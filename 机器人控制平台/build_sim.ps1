$ErrorActionPreference = 'Stop'
$compiler = (Get-Command g++ -CommandType Application -ErrorAction Stop).Source
Push-Location $PSScriptRoot
try {
    $eigen = if (Test-Path 'framework/eigen/Eigen/Geometry') { 'framework/eigen' } else { '../eigen' }
    $tmp = 'sim_' + [guid]::NewGuid().ToString('N') + '.exe'
    & $compiler -std=c++11 -O2 -Wall -Wextra -static -s -DPANEL_SIM_ONLY -isystem $eigen panel_engine.cpp motion.cpp -pthread -o $tmp
    if ($LASTEXITCODE) { throw '模拟内核编译失败。' }
    Move-Item -LiteralPath $tmp -Destination 'panel_sim.exe' -Force
    Write-Output 'panel_sim.exe'
} finally { Pop-Location }
