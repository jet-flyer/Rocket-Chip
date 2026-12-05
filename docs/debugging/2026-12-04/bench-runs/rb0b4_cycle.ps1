param([Parameter(Mandatory=$true)][int]$N,[int]$WaitSec=180)
$ErrorActionPreference='Continue'
$d=Join-Path $env:TEMP 'rc-v7'; $tag="rb0b4_C$N"; $log=Join-Path $d "${tag}_run.log"; $raw=Join-Path $d "$tag.log"
$uf2='C:\Users\pow-w\Documents\Rocket-Chip-rollback-0b4fcfc0\build_station_flight\rocketchip.uf2'
$ocdRoot=Join-Path $env:USERPROFILE '.pico-sdk\openocd\0.12.0+dev'; $ocd=Join-Path $ocdRoot 'openocd.exe'; $scr=Join-Path $ocdRoot 'scripts'
$snap=Join-Path $d 'snap_0b4.cfg'; $rst=Join-Path $d 'pre3_reset2.cfg'; $ser='BEC71B8EDC6AEBD1'
function L([string]$m){ $s=('{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'),$m); [IO.File]::AppendAllText($log,$s+"`r`n"); Write-Host $s }
function Procs { Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^(python|pythonw|picotool|openocd|putty|plink|kitty|ttermpro|mobaxterm|realterm)\d*(\.exe)?$' } }
function RunTimed([string]$exe,[string[]]$argv,[string]$out,[int]$ms){
  $p=Start-Process -FilePath $exe -ArgumentList $argv -RedirectStandardOutput $out -RedirectStandardError ($out+'.err') -NoNewWindow -PassThru
  $null=$p.Handle; if(-not $p.WaitForExit($ms)){ try{$p.Kill()}catch{}; return @{rc=98;timeout=$true;pid=$p.Id} }
  return @{rc=$p.ExitCode;timeout=$false;pid=$p.Id} }
function Peek([string]$suffix){ $o=Join-Path $d "${tag}_peek$suffix.txt"; $r=RunTimed 'python' @((Join-Path $d 'peek_com7.py'),'--seconds','5') $o 18000
  $t=''; try{$t=[IO.File]::ReadAllText($o)}catch{}; $st='UNKNOWN'; if($t -match 'STATUS=([A-Z_]+)'){$st=$Matches[1]} elseif($r.timeout){$st='TIMEOUT'}
  $up=''; if($t -match '(?s).*Up:\s*(\d+)\s*s'){$up=$Matches[1]}; L ("PEEK status=$st station_up_s=$up"); return $st }
function Ocd([string]$cfg,[string]$out){ $r=RunTimed $ocd @('-s',$scr,'-f','interface/cmsis-dap.cfg','-f','target/rp2350.cfg','-f',$cfg) $out 20000; if($r.timeout){L 'OpenOCD timeout, killed'}; return $r }
function Probe([string]$name){ $pf=Join-Path $d "${tag}_$name.txt"; [void](Ocd $snap $pf); Copy-Item ($pf+'.err') $pf -Force -ea 0
  $ln=Get-Content $pf -ea 0 | ? { $_ -match '^(CRASH|CM0_|CM1_|INFAULT)' }; foreach($x in $ln){L "  $x"}
  $c=($ln | ? { $_ -match '^CRASH' }) -join ''; return @{crash=$c; sig=($c -match 'CRASH 0xc0defa02 0x4 0x0 0x0 0x0 0x0 0x80082 0x2'); lines=$ln} }
function ResetVerify([string]$why){ foreach($i in 1..3){ L "reset try $i ($why)"; $ro=Join-Path $d "${tag}_reset${why}$i.txt"; [void](Ocd $rst $ro); Start-Sleep 8
    $pr=Probe "postreset$i"; $cleared = ($pr.crash -match 'CRASH 0x0 ')
    $st=Peek "_verify$i"
    L ("verify: crash_cleared=$cleared peek=$st"); if($st -eq 'TALKING'){ return $true } }
  return $false }
Set-Content $log '' -Encoding ascii
L "=== $tag start (0b4fcfc0, peek at load+${WaitSec}s) ==="
$f=@(Procs); if($f.Count -gt 0){ L ('foreign/other python/picotool/openocd present: '+(($f|%{"$($_.ProcessId) $($_.Name) $($_.CommandLine)"}) -join ' | ')); $dl=(Get-Date).AddMinutes(6); while(@(Procs).Count -gt 0 -and (Get-Date) -lt $dl){Start-Sleep 10}; if(@(Procs).Count -gt 0){L 'BLOCKED'; exit 10} }
L 'process list clean'
$st=Peek '_pre'
if($st -ne 'TALKING'){ L 'station not talking before flash: probe read, reset, verify'; $pr=Probe 'prehang'; L ("sig_match=$($pr.sig)"); if(-not (ResetVerify 'pre')){ L 'RESULT=ABORT station could not be recovered'; exit 3 } }
$lo=Join-Path $d "${tag}_load.txt"
$r=RunTimed 'picotool' @('load',$uf2,'-f','--ser',$ser) $lo 60000
$t=''; try{$t=[IO.File]::ReadAllText($lo)}catch{}
$ok=($t -match 'back into application mode') -and ($r.rc -eq 0); $tLoad=Get-Date; L ("load rc=$($r.rc) ok=$ok")
if(-not $ok){ L 'load failed (board not accepting reboot)'; $pr=Probe 'loadfail'; L ("sig_match=$($pr.sig)"); [void](ResetVerify 'lf'); L 'RESULT=LOADFAIL'; exit 2 }
L "Part A method: not touching COM7 for $WaitSec s"; Start-Sleep -Seconds $WaitSec
$st=Peek '_final'
if($st -eq 'TALKING'){ L 'RESULT=CLEAN'; exit 0 }
$pr=Probe 'hang'; L ("sig_match=$($pr.sig)"); if($pr.sig){ L 'RESULT=HUNG (signature)' } else { L "RESULT=NOT_TALKING (crash record: $($pr.crash))" }
[void](ResetVerify 'h'); exit 2
