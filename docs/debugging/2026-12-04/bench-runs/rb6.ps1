Set-Location 'C:\Users\pow-w\Documents\Rocket-Chip-rollback6'
$sha = git rev-parse HEAD
foreach($i in 1..3){
  "=== round $i $(Get-Date -Format HH:mm:ss)"
  python -u scripts/bench_sim.py --commit $sha 2>&1 | Select-String 'RESULT|FAIL|ERROR' | % Line
  "vehicle rc=$LASTEXITCODE"
  python -u scripts/station_bench_sim.py --commit $sha 2>&1 | Out-String
  "station rc=$LASTEXITCODE"
}