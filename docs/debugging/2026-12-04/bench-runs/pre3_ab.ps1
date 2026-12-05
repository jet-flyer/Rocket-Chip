param([Parameter(Mandatory=$true)][ValidateSet('A','B')][string]$Part, [Parameter(Mandatory=$true)][int]$N)
$ErrorActionPreference='Continue'
$d=Join-Path $env:TEMP 'rc-v7'
$tag="pre3_$Part$N"
$log=Join-Path $d "$tag.log"
$work='C:\Users\pow-w\Documents\Rocket-Chip-rollback-pre3'
$uf2=Join-Path $work 'build_station_flight\rocketchip.uf2'
$ocdRoot=Join-Path $env:USERPROFILE '.pico-sdk\openocd\0.12.0+dev'
$ocd=Join-Path $ocdRoot 'openocd.exe'
$scr=Join-Path $ocdRoot 'scripts'
$snap=Join-Path $d 'snap_rb6.cfg'
$rst=Join-Path $d 'pre3_reset2.cfg'
$ser='BEC71B8EDC6AEBD1'
function L([string]$m){ $s=('{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'),$m); [IO.File]::AppendAllText($log,$s+"`r`n"); Write-Output $s }
function Procs { Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^(python|pythonw|picotool|openocd|putty|plink|kitty|ttermpro|mobaxterm|realterm)\d*(\.exe)?$' } }
function MineStale { Procs | Where-Object { $_.CommandLine -match 'rc-v7\\(peek_com7|peek7|hold_dtr)' } }
function Foreign { Procs | Where-Object { $_.CommandLine -notmatch 'rc-v7\\(peek_com7|peek7|hold_dtr)' } }
function RunTimed([string]$exe,[string[]]$argv,[string]$out,[int]$ms){
  $p=Start-Process -FilePath $exe -ArgumentList $argv -RedirectStandardOutput $out -RedirectStandardError ($out+'.err') -NoNewWindow -PassThru
  $null=$p.Handle; if(-not $p.WaitForExit($ms)){ try{$p.Kill()}catch{}; return @{rc=98;timeout=$true;pid=$p.Id} }
  return @{rc=$p.ExitCode;timeout=$false;pid=$p.Id}
}
function Peek([double]$sec){
  $out=Join-Path $d "${tag}_peek.txt"
  $r=RunTimed 'python' @((Join-Path $d 'peek_com7.py'),'--seconds',"$sec") $out ([int](($sec+12)*1000))
  $t=''; if(Test-Path $out){ try{$t=[IO.File]::ReadAllText($out)}catch{} }
  $st='UNKNOWN'; if($t -match 'STATUS=([A-Z_]+)'){$st=$Matches[1]} elseif($r.timeout){$st='TIMEOUT'}
  $up=''; if($t -match '(?s).*Up:\s*(\d+)\s*s'){ $up=$Matches[1] }
  $vu=''; if($t -match '(?s).*Veh up:\s*(\d+)\s*s'){ $vu=$Matches[1] }
  $of=''; if($t -match 'open fail ([^\r\n]*)'){ $of=$Matches[1] }
  L ("PEEK status={0} station_up_s={1} veh_up_s={2} {3}" -f $st,$up,$vu,$of)
  if($r.timeout){ L ("peek process {0} timed out and was killed (alive? {1})" -f $r.pid,[bool](Get-Process -Id $r.pid -ea 0)) }
  return $st
}
function Ocd([string]$cfg,[string]$out){
  $r=RunTimed $ocd @('-s',$scr,'-f','interface/cmsis-dap.cfg','-f','target/rp2350.cfg','-f',$cfg) $out 20000
  if($r.timeout){ L 'OpenOCD timeout, killed own process' }
  return $r
}
function Hang([string]$why){
  L "NOT TALKING: $why -- non-halting probe read first"
  $pf=Join-Path $d "${tag}_probe.txt"
  [void](Ocd $snap $pf); Copy-Item ($pf+'.err') $pf -Force -ea 0
  $lines=Get-Content ($pf+'.err') -ea 0 | Where-Object { $_ -match '^(CRASH|CM0_|CM1_|INFAULT)' }
  foreach($x in $lines){ L "  $x" }
  $crash=($lines | Where-Object { $_ -match '^CRASH' }) -join ''
  $sig = ($crash -match 'CRASH 0xc0defa02 0x4 0x0 0x0 0x0 0x0 0x80082 0x2')
  $pc = (($lines | Where-Object { $_ -match '^CM0_PCSR' }) -join '') -match '0x10011150'
  L ("signature_match crash_record={0} cm0_pc_0x10011150={1}" -f $sig,$pc)
  L 'reset with pre3_reset2.cfg'
  $ro=Join-Path $d "${tag}_reset.txt"
  [void](Ocd $rst $ro)
  Start-Sleep 6
  L ('post-reset listed ports: ' + ([IO.Ports.SerialPort]::GetPortNames() -join ','))
  return @{sig=$sig;pc=$pc}
}
Set-Content -Path $log -Value '' -Encoding ascii
L "=== $tag start ==="
# 1. process hygiene
$mine=@(MineStale)
foreach($p in $mine){ L ("stopping stale own process {0} {1}" -f $p.ProcessId,$p.CommandLine); Stop-Process -Id $p.ProcessId -Force -ea 0 }
$dl=(Get-Date).AddMinutes(8)
while(@(Foreign).Count -gt 0 -and (Get-Date) -lt $dl){ L ('waiting for other process(es): ' + ((Foreign | % { "$($_.ProcessId) $($_.Name) $($_.CommandLine)" }) -join ' | ')); Start-Sleep 15 }
if(@(Foreign).Count -gt 0){ L 'BLOCKED: foreign processes still present, not touching boards'; exit 10 }
L ('process list clean; mine-left=' + @(MineStale).Count + ' ports=' + ([IO.Ports.SerialPort]::GetPortNames() -join ','))
# 2. flash
L "picotool load -f --ser $ser"
$lo=Join-Path $d "${tag}_load.txt"
function DoLoad { $r=RunTimed 'picotool' @('load',$uf2,'-f','--ser',$ser) $lo 60000; $t=''; try{$t=[IO.File]::ReadAllText($lo)}catch{}; $ok = ($t -match 'back into application mode') -and ($r.rc -eq 0); L ("load rc={0} timeout={1} ok={2}" -f $r.rc,$r.timeout,$ok); return $ok }
$ok=DoLoad
$tLoad=Get-Date
if(-not $ok){
  L ('load failed: ' + ((Get-Content $lo -ea 0 | Select -First 3) -join ' / '))
  $h=Hang 'load failed (board did not accept reboot request; pre-flash state)'
  L ("PRE-FLASH STATE was hung: sig={0} pc={1}; retrying load once after reset" -f $h.sig,$h.pc)
  $ok=DoLoad; $tLoad=Get-Date
  if(-not $ok){ L 'load failed again; RESULT=ABORT(load_failed)'; exit 3 }
  L 'NOTE: this cycle started from a board that was hung before the flash'
}if($Part -eq 'A'){
  L 'Part A: not touching COM7 for 180 s'
  Start-Sleep -Seconds 180
  $st=Peek 6
  if($st -eq 'TALKING'){ L 'RESULT=CLEAN'; exit 0 }
  $h=Hang "peek status=$st"
  L ("RESULT=HUNG sig={0} pc={1}" -f $h.sig,$h.pc); exit 2
} else {
  L 'Part B: DTR-hold, read nothing for 60 s'
  $ho=Join-Path $d "${tag}_hold.txt"
  $hr=RunTimed 'python' @((Join-Path $d 'hold_dtr.py'),'60','8') $ho 90000
  L ("hold rc={0} timeout={1} :: {2}" -f $hr.rc,$hr.timeout,((Get-Content $ho -ea 0) -join ' | '))
  if($hr.timeout){ L ("hold process alive after kill? {0}" -f [bool](Get-Process -Id $hr.pid -ea 0)) }
  L 'COM7 closed; waiting 60 s'
  Start-Sleep -Seconds 60
  $st=Peek 6
  if($st -eq 'TALKING'){ L 'RESULT=CLEAN'; exit 0 }
  $h=Hang "peek status=$st"
  L ("RESULT=HUNG sig={0} pc={1}" -f $h.sig,$h.pc); exit 2
}

