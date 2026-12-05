param([Parameter(Mandatory=$true)][int]$N,[int]$WaitSec=180)
$ErrorActionPreference='Continue'
$d=Join-Path $env:TEMP 'rc-v7'
$tag="gpson_G$N"
$log=Join-Path $d "${tag}_run.log"
$uf2='C:\Users\pow-w\Documents\Rocket-Chip-diag-q\build_station_flight\rocketchip.uf2'
$ocdRoot=Join-Path $env:USERPROFILE '.pico-sdk\openocd\0.12.0+dev'
$ocd=Join-Path $ocdRoot 'openocd.exe'
$scr=Join-Path $ocdRoot 'scripts'
$full=Join-Path $d 'gpson_full.cfg'
$gcfg=Join-Path $d 'gpson_diag.cfg'
$snap=Join-Path $d 'snap_diagq.cfg'
$maxcfg=Join-Path $d 'diagq_maxdt.cfg'
$rst=Join-Path $d 'pre3_reset2.cfg'
$ser='BEC71B8EDC6AEBD1'
function L([string]$m){ $s=('{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'),$m); [IO.File]::AppendAllText($log,$s+"`r`n"); Write-Host $s }
function Procs { Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^(python|pythonw|picotool|openocd|putty|plink|kitty|ttermpro|mobaxterm|realterm)\d*(\.exe)?$' } }
function RunTimed([string]$exe,[string[]]$argv,[string]$out,[int]$ms){
  $p=Start-Process -FilePath $exe -ArgumentList $argv -RedirectStandardOutput $out -RedirectStandardError ($out+'.err') -NoNewWindow -PassThru
  $null=$p.Handle
  if(-not $p.WaitForExit($ms)){ try{$p.Kill()}catch{}; return @{rc=98;timeout=$true;pid=$p.Id} }
  return @{rc=$p.ExitCode;timeout=$false;pid=$p.Id}
}
function ParsePeek([string]$path){
  $t=''; try{$t=[IO.File]::ReadAllText($path)}catch{}
  $plain=$t -replace '\x1b\[[0-9;]*[A-Za-z]',''
  $st='UNKNOWN'
  if($plain -match 'STATUS=([A-Z_]+)'){ $st=$Matches[1] }
  $gps='(not seen)'
  $gm=[regex]::Match($plain,'Stn GPS:\s*([^\r\n]+)')
  if($gm.Success){ $gps=($gm.Groups[1].Value -replace '\s+',' ').Trim() }
  $up='n/a'
  $um=[regex]::Matches($plain,'Stn GPS:[^\r\n]*?Up:\s*(\d+)\s*s')
  if($um.Count){ $up=$um[$um.Count-1].Groups[1].Value }
  return @{status=$st; gps=$gps; up=$up; raw=$plain}
}
function Peek([string]$suffix){
  $o=Join-Path $d "${tag}_peek$suffix.txt"
  $r=RunTimed 'python' @((Join-Path $d 'peek_com7.py'),'--seconds','6') $o 20000
  $p=ParsePeek $o
  if($r.timeout -and $p.status -eq 'UNKNOWN'){ $p.status='TIMEOUT' }
  L ("PEEK status=$($p.status) gps='$($p.gps)' station_up_s=$($p.up)")
  return $p
}
function PeekPatient([string]$suffix){
  $p=Peek $suffix
  if($p.status -eq 'TALKING'){ return $p }
  # COM7 can drop briefly around USB re-enumeration; wait and try twice more
  Start-Sleep 6
  $p=Peek ($suffix + 'b')
  if($p.status -eq 'TALKING'){ return $p }
  Start-Sleep 8
  return (Peek ($suffix + 'c'))
}
function Ocd([string]$cfg,[string]$out){
  $r=RunTimed $ocd @('-s',$scr,'-f','interface/cmsis-dap.cfg','-f','target/rp2350.cfg','-f',$cfg) $out 20000
  if($r.timeout){ L 'OpenOCD timeout, killed own process' }
  Copy-Item ($out+'.err') $out -Force -ea 0
  return $r
}
function SmallProbe([string]$name){
  $pf=Join-Path $d "${tag}_$name.txt"
  [void](Ocd $snap $pf)
  $ln=Get-Content $pf -ea 0 | Where-Object { $_ -match '^(CRASH|CM0_|CM1_|INFAULT)' }
  foreach($x in $ln){ L "  $x" }
  return (($ln | Where-Object { $_ -match '^CRASH' }) -join ' ')
}
function CrashLooksHang([string]$crash,[string]$fulltext){
  if($fulltext -match 'INFAULT 0x1'){ return $true }
  if($crash -match 'CRASH 0xc0defa02'){ return $true }
  if($fulltext -match 'QSNAP 0xd1a6130' -or $fulltext -match 'QSNAP 0x0d1a6130'){ return $true }
  return $false
}
function FullRead([string]$why,[string]$dest){
  L "HANG-CHECK ($why): non-halting full probe read BEFORE any reset"
  if(-not $dest){ $dest=Join-Path $d "${tag}_probe.txt" }
  [void](Ocd $full $dest)
  L "saved $dest"
  foreach($x in (Get-Content $dest | Where-Object { $_ -match '^(CRASH|INFAULT|CM0_|CM1_|QIDX|QCUR|QSNAP)' })){
    $line=$x; if($line.Length -gt 220){ $line=$line.Substring(0,220)+'...' }
    L "  $line"
  }
  $txt=''; try{$txt=[IO.File]::ReadAllText($dest)}catch{}
  $crash=((Get-Content $dest | Where-Object { $_ -match '^CRASH' }) -join ' ')
  return (CrashLooksHang $crash $txt)
}
function ResetVerify([string]$why){
  foreach($i in 1..1){
    L "reset try $i ($why)"
    [void](Ocd $rst (Join-Path $d "${tag}_reset${why}$i.txt"))
    Start-Sleep 8
    $c=SmallProbe "postreset$i"
    $cleared=($c -match 'CRASH 0x0 ')
    $p=PeekPatient "_verify$i"
    L ("verify: crash_cleared=$cleared peek=$($p.status)")
    if($cleared -and $p.status -eq 'TALKING'){ return $true }
  }
  return $false
}
function MaxDtRead{
  $f=Join-Path $d "${tag}_maxdt.txt"
  if(@(Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^openocd' }).Count -gt 0){ L 'stray openocd, skip maxdt'; return }
  [void](Ocd $maxcfg $f)
  L "maxdt saved $f"
  foreach($x in (Get-Content $f | Where-Object { $_ -match '^(QSNAP0|QIDX|QMAXDT|QMAXSIG)' })){ L "  $x" }
}

function GpsRead{
  $f=Join-Path $d "${tag}_gpsdiag.txt"
  if(@(Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^openocd' }).Count -gt 0){ L 'stray openocd, skip gpsdiag'; return }
  [void](Ocd $gcfg $f)
  foreach($x in (Get-Content $f | Where-Object { $_ -match '^(GPSDIAG|CRASH|QSNAP|QIDX|QMAXDT|QMAXSIG|CM0_)' })){ $line=$x; if($line.Length -gt 200){$line=$line.Substring(0,200)+'...'}; L "  $line" }
}
Set-Content $log '' -Encoding ascii
L "=== $tag start (GPS PLUGGED IN, diag-q image with g_gpsdiag marker, wait ${WaitSec}s) ==="
$f=@(Procs)
if($f.Count -gt 0){
  L ('other processes present: '+(($f | ForEach-Object { "$($_.ProcessId) $($_.Name) $($_.CommandLine)" }) -join ' | '))
  $dl=(Get-Date).AddMinutes(6)
  while(@(Procs).Count -gt 0 -and (Get-Date) -lt $dl){ Start-Sleep 10 }
  if(@(Procs).Count -gt 0){ L 'BLOCKED'; exit 10 }
}
L 'process list clean'

$pre=PeekPatient '_pre'
if($pre.status -ne 'TALKING'){
  $isHang=FullRead 'station not talking at cycle start' (Join-Path $d "${tag}_probe.txt")
  if($isHang){
    Copy-Item (Join-Path $d "${tag}_probe.txt") (Join-Path $d 'gpson_hang.txt') -Force
    L 'RESULT=HUNG (before flash, confirmed by crash/snap)'
    L 'STOP: no reset/reflash after hang'
    exit 2
  }
  L 'not talking and no crash/snap at start'
  L 'RESULT=ABORT station silent at start, no evidence; not resetting'; exit 3
}

$lo=Join-Path $d "${tag}_load.txt"
$ok=$false
$resetUsed=$false; foreach($try in 1..2){
  $r=RunTimed 'picotool' @('load',$uf2,'-f','--ser',$ser) $lo 60000
  $t=''; try{$t=[IO.File]::ReadAllText($lo)}catch{}
  $ok=($t -match 'back into application mode') -and ($r.rc -eq 0)
  L ("load try $try rc=$($r.rc) ok=$ok")
  if($ok){ break }
  L 'picotool load failed; peeking to see if the station is still alive (a live-station rc=-7 is NOT a hang)'
  $chk=PeekPatient "_loadfail$try"
  if($chk.status -eq 'TALKING'){
    L "load failed but station is talking, gps='$($chk.gps)'; not a hang; retrying"
    Start-Sleep 15
    continue
  }
  $isHang=FullRead 'load failed AND station still not talking after retries' (Join-Path $d "${tag}_probe.txt")
  if($isHang){
    Copy-Item (Join-Path $d "${tag}_probe.txt") (Join-Path $d 'gpson_hang.txt') -Force
    L 'RESULT=HUNG (silent after failed load, confirmed by crash/snap)'
    L 'STOP: no reset/reflash after hang'
    exit 2
  }
  if($resetUsed){ L 'RESULT=ABORT silent again after the one allowed reset'; exit 3 }; L 'silent after load fail, empty crash/snap: ONE verified probe reset (logged)'; $resetUsed=$true; $rv=ResetVerify 'lf'; L "reset verified=$rv"
  Start-Sleep 15
}
if(-not $ok){ L 'RESULT=LOADFAIL (station was alive or unrecovered without hang evidence); no reset'; exit 4 }

L "flashed; not touching COM7 for $WaitSec s"
Start-Sleep -Seconds $WaitSec
$fin=PeekPatient '_final'
if($fin.status -eq 'TALKING'){
  L ("RESULT=CLEAN gps='$($fin.gps)' up=$($fin.up)")
  GpsRead
  exit 0
}
$isHang=FullRead ("peek after ${WaitSec}s wait status=$($fin.status)") (Join-Path $d "${tag}_probe.txt")
if($isHang){
  Copy-Item (Join-Path $d "${tag}_probe.txt") (Join-Path $d 'gpson_hang.txt') -Force
  L 'RESULT=HUNG (silent after wait, confirmed by crash/snap)'
    L 'STOP: no reset/reflash after hang'
  exit 2
}
# silent but no snap/crash: one more peek, still no reset-as-hang
L 'no crash/snap after silent peek; one more peek, no reset yet'
$fin2=PeekPatient '_final2'
if($fin2.status -eq 'TALKING'){ L ("RESULT=CLEAN (late) gps='$($fin2.gps)'"); GpsRead; exit 0 }
L 'RESULT=NOT_TALKING (no crash/snap evidence; not calling this a hang; no reset)'
exit 5

