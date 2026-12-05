param([Parameter(Mandatory=$true)][int]$Cycle)

$ErrorActionPreference = 'Continue'
$logDir = Join-Path $env:TEMP 'rc-v7'
$log = Join-Path $logDir ("pre3_cycle{0}.log" -f $Cycle)
$peekPy = Join-Path $logDir 'peek_com7.py'
$work = 'C:\Users\pow-w\Documents\Rocket-Chip-rollback-pre3'
$uf2 = Join-Path $work 'build_station_flight\rocketchip.uf2'
$elf = Join-Path $work 'build_station_flight\rocketchip.elf'
$ocdRoot = Join-Path $env:USERPROFILE '.pico-sdk\openocd\0.12.0+dev'
$ocd = Join-Path $ocdRoot 'openocd.exe'
$scripts = Join-Path $ocdRoot 'scripts'
$snap = Join-Path $logDir 'snap_rb6.cfg'
$resetCfg = Join-Path $logDir 'pre3_reset2.cfg'
$ser = 'BEC71B8EDC6AEBD1'

function Stamp { param($m) $line = '{0}  {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $m; $line | Tee-Object -FilePath $log -Append }

function OtherBusy {
    $hits = @()
    Get-CimInstance Win32_Process | Where-Object { $_.Name -match 'python|openocd|picotool|git|cmake|ninja' } | ForEach-Object {
        $cmd = $_.CommandLine
        if (-not $cmd) { return }
        if ($cmd -match 'pre_push_gate|bench_sim|station_bench_sim|flash_elf_halt_write|picotool|openocd') {
            $hits += ('{0} {1} {2}' -f $_.ProcessId, $_.Name, $cmd)
        }
    }
    return $hits
}

function RunOcd([string]$cfg, [string]$outPath) {
    $p = Start-Process -FilePath $ocd -ArgumentList @('-s', $scripts, '-f', 'interface/cmsis-dap.cfg', '-f', 'target/rp2350.cfg', '-f', $cfg) -RedirectStandardError $outPath -RedirectStandardOutput ($outPath + '.stdout') -NoNewWindow -PassThru
    if (-not $p.WaitForExit(20000)) {
        Stamp 'ERROR: OpenOCD timeout - killing our process'
        try { $p.Kill() } catch {}
        return 99
    }
    return $p.ExitCode
}

function HangCapture([string]$why) {
    Stamp ("HANG: {0} -- non-halting probe read first" -f $why)
    $probe = Join-Path $logDir 'pre3_station_probe.txt'
    $rc = RunOcd $snap $probe
    Stamp ("probe openocd rc={0} saved {1}" -f $rc, $probe)
    Get-Content $probe -ErrorAction SilentlyContinue | Tee-Object -FilePath $log -Append
    Stamp 'reset with pre3_reset2.cfg after probe read'
    $rstOut = Join-Path $logDir ('pre3_cycle{0}_hang_reset.txt' -f $Cycle)
    $rr = RunOcd $resetCfg $rstOut
    Stamp ("reset openocd rc={0}" -f $rr)
    Get-Content $rstOut -ErrorAction SilentlyContinue | Select-Object -Last 8 | Tee-Object -FilePath $log -Append
}

function Peek([double]$seconds, [double]$wait, [switch]$requireBanner) {
    $args = @($peekPy, '--seconds', $seconds)
    if ($wait -gt 0) { $args += @('--wait', $wait) }
    if ($requireBanner) { $args += '--require-banner' }
    $tmp = Join-Path $logDir ('pre3_cycle{0}_peektmp.txt' -f $Cycle)
    $p = Start-Process -FilePath 'python' -ArgumentList $args -RedirectStandardOutput $tmp -RedirectStandardError ($tmp + '.err') -NoNewWindow -PassThru
    $limit = [int]((($seconds + $wait) * 1000) + 10000)
    if (-not $p.WaitForExit($limit)) {
        try { $p.Kill() } catch {}
        Stamp 'ERROR: peek timeout'
        return @{ rc = 98; status = 'TIMEOUT'; raw = '' }
    }
    $raw = ''
    if (Test-Path $tmp) { $raw = [System.IO.File]::ReadAllText($tmp) }
    $raw | Tee-Object -FilePath $log -Append | Out-Null
    $status = 'UNKNOWN'
    if ($raw -match 'STATUS=([A-Z_]+)') { $status = $Matches[1] }
    return @{ rc = $p.ExitCode; status = $status; raw = $raw }
}

Set-Content -Path $log -Value ('=== cycle {0} start {1} ===' -f $Cycle, (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'))
Set-Location $work
$sha = (git rev-parse --short HEAD).Trim()
Stamp ("worktree={0} sha={1}" -f $work, $sha)
Stamp 'process check'
$busy = OtherBusy
if ($busy.Count -gt 0) {
    Stamp 'other bench/gate process present; waiting up to 5 minutes'
    $busy | ForEach-Object { Stamp $_ }
    $deadline = (Get-Date).AddMinutes(5)
    while (((Get-Date) -lt $deadline) -and ((OtherBusy).Count -gt 0)) { Start-Sleep 5 }
    $busy = OtherBusy
    if ($busy.Count -gt 0) {
        Stamp 'BLOCKED: other process still active; not flashing'
        $busy | ForEach-Object { Stamp $_ }
        exit 10
    }
    Stamp 'other process finished; continuing'
} else {
    Stamp 'no python/git/openocd/picotool bench processes'
}

Stamp 'pre-flash COM7 peek'
$pre = Peek -seconds 5 -wait 0
if ($pre.status -eq 'SILENT') {
    HangCapture 'COM7 listed but silent before flash'
    Stamp 'STOP after hang'
    exit 2
}

Stamp ("picotool load {0} -f --ser {1}" -f $uf2, $ser)
$loadOut = & picotool load $uf2 -f --ser $ser 2>&1 | Out-String
$loadRc = $LASTEXITCODE
# strip progress bar spam
($loadOut -replace '(?m)^Loading into Flash.*\r?\n','') | Tee-Object -FilePath $log -Append | Out-Null
Stamp ("load rc={0}" -f $loadRc)
if ($loadRc -ne 0) {
    Stamp 'load failed; checking whether station is hung'
    $chk = Peek -seconds 5 -wait 2
    if ($chk.status -eq 'SILENT' -or $chk.status -eq 'NO_PORT' -or $chk.status -eq 'OPEN_FAIL') {
        HangCapture ("load failed rc={0}, COM7 status={1}" -f $loadRc, $chk.status)
        Stamp 'STOP after hang'
        exit 2
    }
    Stamp 'load failed but COM7 still talking; stopping this cycle'
    exit 1
}

Start-Sleep 2
Stamp ("picotool reboot --ser {0}" -f $ser)
$rbOut = & picotool reboot --ser $ser 2>&1 | Out-String
$rbRc = $LASTEXITCODE
$rbOut | Tee-Object -FilePath $log -Append | Out-Null
Stamp ("reboot rc={0}" -f $rbRc)
if ($rbRc -ne 0) {
    Stamp 'picotool reboot failed; trying probe reset pre3_reset2.cfg'
    $rstOut = Join-Path $logDir ('pre3_cycle{0}_reboot_reset.txt' -f $Cycle)
    $rr = RunOcd $resetCfg $rstOut
    Stamp ("probe reset rc={0}" -f $rr)
    Get-Content $rstOut -ErrorAction SilentlyContinue | Select-Object -Last 8 | Tee-Object -FilePath $log -Append
    Stamp 'RESET_METHOD=probe pre3_reset2.cfg (picotool reboot failed)'
} else {
    Stamp 'RESET_METHOD=picotool load + picotool reboot'
}

Stamp 'waiting for COM7 banner (up to 30s)'
$wait = Peek -seconds 6 -wait 30 -requireBanner
if ($wait.status -eq 'SILENT') {
    HangCapture 'COM7 listed but silent after reflash'
    Stamp 'STOP after hang'
    exit 2
}
if ($wait.rc -ne 0) {
    Stamp ("banner wait failed status={0} rc={1}" -f $wait.status, $wait.rc)
    if ($wait.status -eq 'NO_PORT' -or $wait.status -eq 'OPEN_FAIL') {
        # board may still be enumerating; one more peek
        Start-Sleep 3
        $wait2 = Peek -seconds 6 -wait 15 -requireBanner
        if ($wait2.status -eq 'SILENT') {
            HangCapture 'COM7 listed but silent after reflash (second wait)'
            Stamp 'STOP after hang'
            exit 2
        }
        if ($wait2.rc -ne 0) {
            Stamp 'no banner after reflash; stopping cycle'
            exit 1
        }
    } else {
        Stamp 'no banner after reflash; stopping cycle'
        exit 1
    }
} else {
    Stamp 'banner seen'
}

function RunBench {
    Stamp 'station_bench_sim.py --commit 9de6ddb0'
    $benchOut = Join-Path $logDir ('pre3_cycle{0}_bench.txt' -f $Cycle)
    $p = Start-Process -FilePath 'python' -ArgumentList @('-u', 'scripts\station_bench_sim.py', '--commit', '9de6ddb0') -WorkingDirectory $work -RedirectStandardOutput $benchOut -RedirectStandardError ($benchOut + '.err') -NoNewWindow -PassThru
    if (-not $p.WaitForExit(180000)) {
        try { $p.Kill() } catch {}
        Stamp 'ERROR: bench timed out'
        return @{ rc = 98; out = 'TIMEOUT' }
    }
    $txt = ''
    if (Test-Path $benchOut) { $txt = [System.IO.File]::ReadAllText($benchOut) }
    if (Test-Path ($benchOut + '.err')) { $txt += [System.IO.File]::ReadAllText($benchOut + '.err') }
    $txt | Tee-Object -FilePath $log -Append | Out-Null
    Stamp ("bench rc={0}" -f $p.ExitCode)
    return @{ rc = $p.ExitCode; out = $txt }
}

$bench = RunBench
if ($bench.out -match 'leftover / unflashed image' -or $bench.out -match 'no flash record') {
    Stamp 'bench asked for flash record; running --record-only on pre3 station ELF'
    $rec = & python 'scripts\flash_elf_halt_write.py' --elf $elf --record-only 2>&1 | Out-String
    $rec | Tee-Object -FilePath $log -Append | Out-Null
    Stamp 'retrying bench after --record-only'
    $bench = RunBench
}

# 3 minutes of peeks, about one a minute, including a final peek at 3 minutes
# (hangs previously appeared ~2 minutes after flash)
$tBench = Get-Date
Stamp ('post-bench peek window start {0}' -f ($tBench.ToString('yyyy-MM-dd HH:mm:ss')))
$offsets = 0, 60, 120, 180
foreach ($off in $offsets) {
    $target = $tBench.AddSeconds($off)
    $now = Get-Date
    if ($now -lt $target) { Start-Sleep -Milliseconds ([int]($target - $now).TotalMilliseconds) }
    $busy = OtherBusy
    # ignore our own peek/python that hasn't started yet; if someone else's bench, skip
    $foreign = @($busy | Where-Object { $_ -notmatch 'peek_com7' })
    if ($foreign.Count -gt 0) {
        Stamp ("SKIP peek at +{0}s; other process active" -f $off)
        $foreign | ForEach-Object { Stamp $_ }
        continue
    }
    Stamp ("peek +{0}s" -f $off)
    $pk = Peek -seconds 6 -wait 0
    if ($pk.status -eq 'SILENT') {
        HangCapture ("COM7 listed but silent at +{0}s after bench" -f $off)
        Stamp 'STOP after hang'
        exit 2
    }
}

Stamp ("cycle {0} complete, no hang in window" -f $Cycle)
exit 0
