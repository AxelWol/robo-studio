# Serves the app on http://localhost:8777 and relays its commands to the arm.
# Opening the port here (DTR off) does not reset the Mega, so the arm keeps holding its pose.
param([int]$HttpPort=8777,[switch]$NoBrowser)
$ErrorActionPreference='Stop'
. "$PSScriptRoot\braccio.ps1"
$web="$PSScriptRoot\dist"
if(-not (Test-Path "$web\index.html")){ throw 'The app has not been built: dist\index.html is missing' }
$types=@{'.html'='text/html; charset=utf-8';'.js'='text/javascript';'.wasm'='application/wasm'}
$token=[guid]::NewGuid().ToString('N')
$listener=[Net.HttpListener]::new(); $listener.Prefixes.Add("http://localhost:$HttpPort/")
$listener.Start()
$open=$false; $moving=$false; $power=0; $last=[Diagnostics.Stopwatch]::StartNew()
function Send-Reply($ctx,[int]$code,[byte[]]$bytes,[string]$type){
  try { $o=$ctx.Response; $o.StatusCode=$code; $o.ContentType=$type; $o.Headers['Cache-Control']='no-store'; $o.ContentLength64=$bytes.Length; $o.OutputStream.Write($bytes,0,$bytes.Length); $o.Close() } catch {}
}
function Send-Json($ctx,[int]$code,$obj){ Send-Reply $ctx $code ([Text.Encoding]::UTF8.GetBytes(($obj|ConvertTo-Json -Compress))) 'application/json' }
Write-Host "Braccio Studio: http://localhost:$HttpPort  (Ctrl+C to quit)"
if(-not $NoBrowser){ Start-Process msedge "http://localhost:$HttpPort" }
try {
  $pending=$listener.GetContextAsync()
  while($listener.IsListening){
    $got=$pending.Wait(100)
    # Watchdog: if the app goes quiet, the arm freezes where it is.
    if($open -and $moving -and $last.ElapsedMilliseconds -gt 700){ $moving=$false; try{ [void](Stop-Arm); Write-Host "$(Get-Date -Format T) App went quiet: arm frozen" }catch{} }
    if(-not $got){ continue }
    $ctx=$pending.Result; $pending=$listener.GetContextAsync(); $q=$ctx.Request
    try {
      if($q.Url.AbsolutePath -eq '/arm'){
        # The token stops other web pages from moving the arm.
        if($q.HttpMethod -ne 'POST' -or $q.Headers['X-Arm-Token'] -cne $token){ Send-Json $ctx 403 @{error='Reload the page: this session is no longer valid'}; continue }
        if($q.ContentLength64 -gt 2000){ Send-Json $ctx 400 @{error='Request too large'}; continue }
        $m=[IO.StreamReader]::new($q.InputStream).ReadToEnd() | ConvertFrom-Json
        if($m.op -eq 'open'){
          if($m.port -notmatch '^COM\d{1,3}$'){ throw 'Not a serial port name' }
          if($open){ Disconnect-Arm; $open=$false }
          Connect-Arm $m.port; try { $s=Stop-Arm } catch { Disconnect-Arm; throw }; $open=$true
        }
        elseif($m.op -eq 'close'){ if($open){ try{ [void](Stop-Arm) }catch{}; Disconnect-Arm }; $open=$false; $moving=$false; $s=$null }
        elseif(-not $open){ throw 'The arm is not connected' }
        elseif($m.op -eq 'stop'){ $moving=$false; $s=Stop-Arm }
        elseif($m.op -eq 'set'){
          $deg=[double[]]$m.deg; if($deg.Length -ne 6 -or $m.power -notin 0,1,2){ throw 'Bad command' }
          for($i=0;$i -lt 6;$i++){ if(-not ($deg[$i] -ge $Lo[$i]-0.5 -and $deg[$i] -le $Hi[$i]+0.5)){ throw "$($Names[$i]) is outside its limits" } }
          # Full power is only allowed after the soft start, which the user confirms in the app.
          if($m.power -eq 2 -and $power -eq 0){ throw 'Servo power is off' }
          $s=Send-Packet $m.power $deg; $moving=$m.power -eq 2; $last.Restart()
        } else { throw 'Unknown command' }
        $power=if($s){$s.Power}else{0}
        Send-Json $ctx 200 $(if($s){ @{power=$s.Power;deg=$s.Deg} } else { @{ok=$true} })
      } else {
        $name=if($q.Url.AbsolutePath -eq '/'){'index.html'}else{$q.Url.AbsolutePath.TrimStart('/')}
        if($name -notin 'index.html','host.js','robot-ide.js','robot-ide_bg.wasm'){ Send-Json $ctx 404 @{error='Not found'}; continue }
        $b=[IO.File]::ReadAllBytes("$web\$name")
        if($name -eq 'index.html'){ $b=[Text.Encoding]::UTF8.GetBytes([Text.Encoding]::UTF8.GetString($b).Replace('__TOKEN__',$token)) }
        Send-Reply $ctx 200 $b $types[[IO.Path]::GetExtension($name)]
      }
    } catch { Send-Json $ctx 500 @{error=$_.Exception.Message} }
  }
} finally {
  if($open){ try{ [void](Stop-Arm) }catch{}; Disconnect-Arm }
  $listener.Close()
}
