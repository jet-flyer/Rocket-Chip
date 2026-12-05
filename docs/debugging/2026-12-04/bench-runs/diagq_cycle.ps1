param([Parameter(Mandatory=$true)][int]$N,[int]$WaitSec=180)
$ErrorActionPreference='Continue'
$d=Join-Path $env:TEMP 'rc-v7'; $tag="diagq_C$N"; $log=Join-Path $d "${tag}_run.log"
$uf2='C:\Users\pow-w\Documents\Rocket-Chip-diag-q\build_station_flight\rocketchip.uf2'
$ocdRoot=Join-Path $env:USERPROFILE '.pico-sdk\openocd\0.12.0+dev'; $ocd=Join-Path $ocdRoot 'openocd.exe'; $scr=Join-Path $ocdRoot 'scripts'
$snap=Join-Path $d 'snap_diagq.cfg'; $full=Join-Path $d 'diagq_full.cfg'; $rst=Join-Path $d 'pre3_reset2.cfg'; $ser='BEC71B8EDC6AEBD1'
function L([string]$m){ $s=('{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'),$m); [IO.File]::AppendAllText($log,$s+"`r`n"); Write-Host $s }
function Procs { Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^(python|pythonw|picotool|openocd|putty|plink|kitty|ttermpro|mobaxterm|realterm)\d*(\.exe)?$' } }
function RunTimed([string]$exe,[string[]]$argv,[string]$out,[int]$ms){
  $p=Start-Process -FilePath $exe -ArgumentList $argv -RedirectStandardOutput $out -RedirectStandardError ($out+'.err') -NoNewWindow -PassThru
  $null=$p.Handle; if(-not $p.WaitForExit($ms)){ try{$p.Kill()}catch{}; return @{rc=98;timeout=$true;pid=$p.Id} }
  return @{rc=$p.ExitCode;timeout=$false;pid=$p.Id} }
function Peek([string]$suffix){ $o=Join-Path $d "${tag}_peek$suffix.txt"; $r=RunTimed 'python' @((Join-Path $d 'peek_com7.py'),'--seconds','5') $o 18000
  $t=''; try{$t=[IO.File]::ReadAllText($o)}catch{}; $st='UNKNOWN'; if($t -match 'STATUS=([A-Z_]+)'){$st=$Matches[1]} elseif($r.timeout){$st='TIMEOUT'}
  $up='n/a'; $m=[regex]::Matches($t,'Stn GPS:[^\r\n]*?Up:\s*(\d+)\s*s'); if($m.Count){$up=$m[$m.Count-1].Groups[1].Value}
  L ("PEEK status=$st station_up_s=$up"); return $st }
function Ocd([string]$cfg,[string]$out){ $r=RunTimed $ocd @('-s',$scr,'-f','interface/cmsis-dap.cfg','-f','target/rp2350.cfg','-f',$cfg) $out 20000; if($r.timeout){L 'OpenOCD timeout, killed'}; return $r }
function SmallProbe([string]$name){ $pf=Join-Path $d "${tag}_$name.txt"; [void](Ocd $snap $pf); Copy-Item ($pf+'.err') $pf -Force -ea 0
  $ln=Get-Content $pf -ea 0 | ? { $_ -match '^(CRASH|CM0_|CM1_|INFAULT)' }; foreach($x in $ln){L "  $x"}
  return (($ln | ? { $_ -match '^CRASH' }) -join '') }
function ResetVerify([string]$why){ foreach($i in 1..4){ L "reset try $i ($why)"; [void](Ocd $rst (Join-Path $d "${tag}_reset${why}$i.txt")); Start-Sleep 8
    $c=SmallProbe "postreset$i"; $cleared=($c -match 'CRASH 0x0 '); $st=Peek "_verify$i"
    L ("verify: crash_cleared=$cleared peek=$st"); if($cleared -and $st -eq 'TALKING'){ return $true } }
  return $false }
function FullRead([string]$why){ L "HANG ($why): single full non-halting probe read BEFORE any reset"
  $raw=Join-Path $d 'diagq_hang.txt'; [void](Ocd $full $raw); Copy-Item ($raw+'.err') $raw -Force
  L "saved $raw"; foreach($x in (Get-Content $raw | ? { $_ -match '^(CRASH|INFAULT|CM0_|CM1_|QIDX|QCUR)' })){ L "  $x" } }
function MaxDtRead([int]$cyc){ $f=Join-Path $d "diagq_C${cyc}_maxdt.txt"
  if(@(Get-CimInstance Win32_Process | ? { $_.Name -match '^openocd' }).Count -gt 0){ L 'stray openocd present, skipping maxdt read'; return }
  $r=Ocd (Join-Path $d 'diagq_maxdt.cfg') $f; Copy-Item ($f+'.err') $f -Force -ea 0
  L "maxdt read for C$cyc saved to $f"; foreach($x in (Get-Content $f | ? { $_ -match '^(QSNAP0|QIDX|QMAXDT|QMAXSIG|CM0_DHCSR)' })){ L "  $x" } }
Set-Content $log '' -Encoding ascii
L "=== $tag start (diag-q station image, peek at load+${WaitSec}s) ==="
$f=@(Procs); if($f.Count -gt 0){ L ('other processes present: '+(($f|%{"$($_.ProcessId) $($_.Name) $($_.CommandLine)"}) -join ' | ')); $dl=(Get-Date).AddMinutes(6); while(@(Procs).Count -gt 0 -and (Get-Date) -lt $dl){Start-Sleep 10}; if(@(Procs).Count -gt 0){L 'BLOCKED'; exit 10} }
L 'process list clean'
$st=Peek '_pre'
if($st -ne 'TALKING'){
  if($N -eq 1){ L 'station not talking before the first flash (board still on the old image): reset and verify, then continue'; $c=SmallProbe 'prehang'; if(-not (ResetVerify 'pre')){ L 'RESULT=ABORT cannot recover'; exit 3 } }
  else { FullRead 'station not talking at the start of the cycle (diag image idle since last cycle)'; [void](ResetVerify 'h'); L 'RESULT=HUNG(before flash)'; exit 2 }
}
if($N -ge 6 -and -not (Test-Path (Join-Path $d ("diagq_C{0}_maxdt.txt" -f ($N-1)))) -and ($st -eq 'TALKING')){ L ("reading previous cycle C{0} maxdt before this reflash (this cycle started a pre-flash peek first)" -f ($N-1)); MaxDtRead ($N-1) }
$lo=Join-Path $d "${tag}_load.txt"
$ok=$false
foreach($try in 1..3){
  $r=RunTimed 'picotool' @('load',$uf2,'-f','--ser',$ser) $lo 60000
  $t=''; try{$t=[IO.File]::ReadAllText($lo)}catch{}
  $ok=($t -match 'back into application mode') -and ($r.rc -eq 0); $tLoad=Get-Date; L ("load try $try rc=$($r.rc) ok=$ok")
  if($ok){ break }
  $chk=Peek "_loadfail$try"
  if($chk -ne 'TALKING'){ FullRead 'load failed and station is not talking'; [void](ResetVerify 'lf'); L 'RESULT=HUNG(load failed, not talking)'; exit 2 }
  L 'load failed but station is talking (picotool could not reach it); not a hang, retrying'; Start-Sleep 5
}
if(-not $ok){ L 'RESULT=LOADFAIL (picotool, station alive)'; exit 4 }L "Part A method: not touching COM7 for $WaitSec s"; Start-Sleep -Seconds $WaitSec
$st=Peek '_final'
if($st -eq 'TALKING'){ L 'RESULT=CLEAN'; MaxDtRead $N; exit 0 }
FullRead "peek status=$st"; L 'RESULT=HUNG'
[void](ResetVerify 'h'); exit 2



