$d=Join-Path $env:TEMP 'rc-v7'; $sum=Join-Path $d 'gpson_summary.log'
function S($m){ Add-Content $sum $m }
S "driver start $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') GPS plugged in, diag-q image uf2 sha256 565CEF5160368B2F752F8378464E63CDE5485524BFA54A82435D358A8F4802F1"
foreach($n in 1..25){
  & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $d 'gpson_cycle.ps1') -N $n *> (Join-Path $d "gpson_G${n}_console.txt")
  $rc=$LASTEXITCODE; S "$(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') G$n exit=$rc"
  if($rc -ne 0){ S "stopping at G$n"; break }
}
S "driver done $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
