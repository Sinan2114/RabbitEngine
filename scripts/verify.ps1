# Repeatable public-entry-point validation. Only writes generated files below artifacts/.
# PowerShell 7. Run from any directory after cargo is installed.
[CmdletBinding()]param([switch]$SkipWindow)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
Push-Location -LiteralPath $root
try {
  cargo test --workspace --locked --release
  if ($LASTEXITCODE) {throw 'Cargo release tests failed'}
  cargo build --locked --release -p rabbit-lab
  if ($LASTEXITCODE) {throw 'Cargo build failed'}
  $exe=Join-Path $root 'target/release/rabbit-lab.exe'
  $dir=Join-Path $root 'artifacts/validation'
  New-Item -ItemType Directory -Force -Path $dir | Out-Null
  function Run-Report($name,[string[]]$cli) {
    $out=& $exe @cli
    if ($LASTEXITCODE) {throw "rabbit-lab $name failed"}
    $body=$out -join [Environment]::NewLine
    $j=$body | ConvertFrom-Json
    [IO.File]::WriteAllText((Join-Path $dir "$name.json"),$body)
    $j
  }
  $hi=Run-Report 'bench-720-close' @('bench','--width','1280','--height','720','--detail','close','--frames','300')
  $lo=Run-Report 'bench-540-far' @('bench','--width','960','--height','540','--detail','far','--no-sss','--frames','300')
  if ($hi.covered_pixels -le 0 -or $lo.covered_pixels -le 0) {throw 'Blank render'}
  $a=Run-Report 'load-compare' @('compare','--width','1280','--height','720','--angle-deg','90','--load-kg','1','--out','artifacts/arm')
  $b=Run-Report 'load-compare-no-sss' @('compare','--width','1280','--height','720','--angle-deg','90','--load-kg','1','--no-sss','--out','artifacts/arm-no-sss')
  if ($a.changed_pixels -le 0 -or $a.max_displacement_mm -le 0) {throw 'Load failed to reach renderer'}
  if ((Get-FileHash 'artifacts/arm/loaded.png').Hash -eq (Get-FileHash 'artifacts/arm-no-sss/loaded.png').Hash) {throw 'Diffusion toggle had no visible effect'}
  if (!$SkipWindow) {
    $w=Run-Report 'window-smoke' @('view','--width','1280','--height','720','--hidden','--frames','120')
    if ($w.presented_frames -ne 120) {throw 'Did not present exactly 120 frames'}
  }
  function Request($id,$method,$params) {
    $r=@{jsonrpc='2.0';method=$method;params=$params}
    if ($null -ne $id) {$r['id']=$id}
    $r|ConvertTo-Json -Compress -Depth 10
  }
  $commands=@(
    (Request 1 'initialize' @{protocolVersion='2025-11-25';capabilities=@{};clientInfo=@{name='native-smoke';version='1'}})
    (Request $null 'notifications/initialized' @{})
    (Request 2 'tools/list' @{})
    (Request 3 'tools/call' @{name='engine_configure';arguments=@{load_kg=1.5;pressure_pa=8000;width=640;height=360;detail='far'}})
    (Request 4 'tools/call' @{name='engine_step';arguments=@{steps=120}})
    (Request 5 'tools/call' @{name='engine_benchmark';arguments=@{frames=3}})
    (Request 6 'tools/call' @{name='engine_step';arguments=@{steps=601}})
    (Request 7 'tools/call' @{name='not_a_tool';arguments=@{}})
    (Request 8 'tools/call' @{name='engine_state';arguments=@{}})
  )
  $lines=$commands | & $exe mcp
  if ($LASTEXITCODE -or $lines.Count -ne 8) {throw 'MCP framing or exit failure'}
  [IO.File]::WriteAllLines((Join-Path $dir 'mcp-smoke.jsonl'),[string[]]$lines)
  $reply=@($lines|ForEach-Object {$_|ConvertFrom-Json})
  if ($reply[0].result.protocolVersion -ne '2025-11-25' -or $reply[1].result.tools.Count -ne 4) {throw 'MCP handshake/list failed'}
  if ($reply[2].result.isError -ne $false -or $reply[3].result.isError -ne $false -or $reply[4].result.isError -ne $false) {throw 'MCP valid call failed'}
  if ($reply[5].result.isError -ne $true -or $reply[6].error.code -ne -32602) {throw 'MCP invalid call was accepted'}
  $state=$reply[7].result.content[0].text|ConvertFrom-Json
  if ($state.live.skin_indentation_m -le 0 -or $state.live.load_kg -ne 1.5 -or $state.last_benchmark.frames -ne 3) {throw 'MCP state mismatch'}
  [pscustomobject]@{tests='passed';mcp='handshake, list, configure, step, GPU benchmark, invalid calls, final state passed';adapter=$hi.adapter.name;p95_ms=$hi.end_to_end_ms.p95;headless_fps=$hi.end_to_end_fps;window_presents=if ($SkipWindow){$null}else{$w.presented_frames};report_directory=$dir}|Format-List
} finally {Pop-Location}
