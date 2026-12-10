@echo off
rem JAKA robot connection check. Double-click to run. Needs nothing installed (uses Windows PowerShell).
rem Read-only: it only asks the robot status questions. Nothing here moves or powers the robot.
set "JAKA_SELF=%~f0"
set "JAKA_DIR=%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$t = Get-Content -Raw -LiteralPath $env:JAKA_SELF; $m = '#PS' + '_START#'; $i = $t.IndexOf($m); Invoke-Expression $t.Substring($i + $m.Length)"
echo.
pause
exit /b
#PS_START#
$ErrorActionPreference = 'Continue'
$script:Lines = New-Object System.Collections.ArrayList
function Log([string]$s = '') { Write-Host $s; [void]$script:Lines.Add($s) }
function Cut([string]$s, [int]$n) { if ($s.Length -gt $n) { return $s.Substring(0, $n) } else { return $s } }
function JCmd([string]$name) { return '{"cmdName":"' + $name + '"}' }

# Pulls complete JSON objects out of $script:Buf, leaves the rest there.
function Take-Json {
    $out = New-Object System.Collections.ArrayList
    $b = $script:Buf
    $depth = 0; $start = -1; $inStr = $false; $esc = $false; $last = 0
    for ($i = 0; $i -lt $b.Length; $i++) {
        $c = $b[$i]
        if ($inStr) {
            if ($esc) { $esc = $false } elseif ($c -eq '\') { $esc = $true } elseif ($c -eq '"') { $inStr = $false }
        } elseif ($c -eq '"') { $inStr = $true }
        elseif ($c -eq '{') { if ($depth -eq 0) { $start = $i }; $depth++ }
        elseif ($c -eq '}' -and $depth -gt 0) {
            $depth--
            if ($depth -eq 0) { [void]$out.Add($b.Substring($start, $i - $start + 1)); $last = $i + 1 }
        }
    }
    $script:Buf = $b.Substring($last)
    return ,$out
}

function Open-Port([string]$ip, [int]$port) {
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $c.BeginConnect($ip, $port, $null, $null)
        if (-not $ar.AsyncWaitHandle.WaitOne(3000)) { $c.Close(); Log ("  port $port" + ': FAILED - no answer in 3 s'); return $null }
        $c.EndConnect($ar)
        $c.NoDelay = $true
        Log ("  port $port" + ': OPEN (' + $sw.ElapsedMilliseconds + ' ms)')
        $script:Buf = ''
        return $c
    } catch {
        Log ("  port $port" + ': FAILED - ' + $_.Exception.Message)
        try { $c.Close() } catch {}
        return $null
    }
}

function Send-Text($c, [string]$text) {
    $bytes = [System.Text.Encoding]::UTF8.GetBytes($text)
    $c.GetStream().Write($bytes, 0, $bytes.Length)
}

# Reads until $want JSON objects arrived or the time is up. Returns a list of @{ms; text}.
function Read-Replies($c, [int]$want, [int]$timeoutMs) {
    $got = New-Object System.Collections.ArrayList
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $st = $c.GetStream()
    $tmp = New-Object byte[] 65536
    while ($got.Count -lt $want -and $sw.ElapsedMilliseconds -lt $timeoutMs) {
        try {
            if ($st.DataAvailable) {
                $n = $st.Read($tmp, 0, $tmp.Length)
                if ($n -le 0) { Log '  (robot closed the connection)'; break }
                $script:Buf += [System.Text.Encoding]::UTF8.GetString($tmp, 0, $n)
                foreach ($o in (Take-Json)) { [void]$got.Add(@{ ms = $sw.ElapsedMilliseconds; text = $o }) }
            } else {
                Start-Sleep -Milliseconds 5
            }
        } catch { Log ('  (read error: ' + $_.Exception.Message + ')'); break }
    }
    return ,$got
}

function Main {
    $ip = Read-Host 'Robot address [10.5.5.100]'
    if ([string]::IsNullOrWhiteSpace($ip)) { $ip = '10.5.5.100' }
    $ip = $ip.Trim()
    Log ('JAKA connection check  ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + '  robot ' + $ip)

    Log ''
    Log "[1] This computer's network"
    try {
        foreach ($l in (ipconfig)) { if ($l -match 'IPv4|Subnet|adapter') { Log ('  ' + $l.Trim()) } }
    } catch { Log '  (could not list)' }

    Log ''
    Log '[2] Ping'
    try {
        if (Test-Connection -ComputerName $ip -Count 2 -Quiet) { Log '  replies received' }
        else { Log '  NO reply to ping (some networks block ping; see port tests)' }
    } catch { Log '  (ping failed to run)' }

    Log ''
    Log '[3] Ports'
    foreach ($p in 10004, 10000) { $x = Open-Port $ip $p; if ($x) { $x.Close() } }
    $c = Open-Port $ip 10001
    if (-not $c) {
        Log ''
        Log 'RESULT: cannot open port 10001. Wrong address, wrong network, or the cabinet is not ready.'
        return
    }

    Log ''
    Log '[4] One question at a time (how the Weld app talks)'
    $names = 'get_version', 'get_robot_state', 'get_joint_pos', 'get_tcp_pos', 'get_port10000_delay_ms', 'get_control_source',
             'get_auto_manual_mode', 'get_curr_tool_id', 'get_curr_user_id', 'get_curr_tool_offset', 'get_dh_param',
             'emergency_stop_status', 'protective_stop_status', 'is_in_servomove'
    $oneOk = 0
    foreach ($n in $names) {
        try { Send-Text $c (JCmd $n) } catch { Log ("  $n" + ': SEND FAILED - ' + $_.Exception.Message); break }
        $r = Read-Replies $c 1 3000
        if ($r.Count -gt 0) { $oneOk++; Log ("  $n" + ': ' + $r[0].ms + ' ms  ' + (Cut $r[0].text 400)) }
        else { Log ("  $n" + ': NO REPLY in 3 s') }
    }

    $together = 0; $rapid = 0; $fresh = 0
    try {
        Log ''
        Log '[5] Three questions sent together in one packet (how the Quest app talks)'
        Send-Text $c ((JCmd 'get_joint_pos') + (JCmd 'get_tcp_pos') + (JCmd 'get_robot_state'))
        $r = Read-Replies $c 3 3000
        $together = $r.Count
        Log ("  replies: $together of 3")
        foreach ($o in $r) { Log ('    ' + $o.ms + ' ms  ' + (Cut $o.text 160)) }

        Log ''
        Log '[6] 20 questions, one every 40 ms, without waiting for answers'
        for ($k = 0; $k -lt 20; $k++) { Send-Text $c (JCmd 'get_joint_pos'); Start-Sleep -Milliseconds 40 }
        $r = Read-Replies $c 20 3000
        $rapid = $r.Count
        Log ("  replies: $rapid of 20")
    } catch { Log ('  (stopped: ' + $_.Exception.Message + ')') }
    try { $c.Close() } catch {}

    Log ''
    Log '[7] Fresh connection, questions sent the instant it opens (Quest app start-up)'
    Start-Sleep -Milliseconds 500
    $c = Open-Port $ip 10001
    if ($c) {
        try {
            Send-Text $c ((JCmd 'get_joint_pos') + (JCmd 'get_tcp_pos') + (JCmd 'get_robot_state'))
            Send-Text $c (JCmd 'get_version')
            $r = Read-Replies $c 4 3000
            $fresh = $r.Count
            Log ("  replies: $fresh of 4")
            foreach ($o in $r) { Log ('    ' + $o.ms + ' ms  ' + (Cut $o.text 160)) }
        } catch { Log ('  (stopped: ' + $_.Exception.Message + ')') }
        try { $c.Close() } catch {}
    }

    Log ''
    Log '[8] Status stream on port 10000 (listening 6 s)'
    $s = Open-Port $ip 10000
    if ($s) {
        $r = Read-Replies $s 1000000 6000
        try { $s.Close() } catch {}
        if ($r.Count -eq 0) { Log '  nothing received in 6 s' }
        else {
            $line = '  ' + $r.Count + ' messages, first after ' + $r[0].ms + ' ms, '
            if ($r.Count -gt 1) { $line += 'about ' + [int](($r[$r.Count - 1].ms - $r[0].ms) / ($r.Count - 1)) + ' ms apart, ' }
            Log ($line + $r[0].text.Length + ' characters each')
            Log ('  has joint positions: ' + $r[0].text.Contains('joint_actual_position') + '   has TCP: ' + $r[0].text.Contains('actual_position'))
            Log ('  start: ' + (Cut $r[0].text 300))
        }
    }

    Log ''
    Log 'RESULT'
    Log ('  one at a time: ' + $oneOk + ' of ' + $names.Count + ' answered')
    Log ("  sent together: $together of 3     rapid: $rapid of 20     fresh connection: $fresh of 4")
    if ($oneOk -gt 0 -and ($together -lt 3 -or $rapid -lt 18 -or $fresh -lt 4)) {
        Log '  -> The robot answers single questions but drops ones sent close together. That is why the Quest app fails.'
    } elseif ($oneOk -gt 0) {
        Log "  -> The robot answers in every pattern from this computer. The Quest app's fault is elsewhere (send log.txt)."
    } else {
        Log '  -> The robot accepted the connection but answered nothing. Is another app connected to it?'
    }
}

try { Main } catch { Log ''; Log ('STOPPED: ' + $_.Exception.Message) }
$path = Join-Path $env:JAKA_DIR 'jaka_diag_result.txt'
try { $script:Lines | Set-Content -LiteralPath $path -Encoding UTF8; Write-Host ''; Write-Host ('Saved: ' + $path) }
catch { Write-Host ('Could not save the result file: ' + $_.Exception.Message) }
