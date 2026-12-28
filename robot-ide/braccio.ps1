# Dot-source this file, then: Connect-Arm; Enable-Arm; Move-Arm -Shoulder 80; Stop-Arm; Disable-Arm; Disconnect-Arm
# Angles in degrees; 90 on every joint is straight up. Gripper 10 (open) to 73 (closed).
$script:Names='Base','Shoulder','Elbow','WristPitch','WristRoll','Gripper'
$script:Lo=0,15,0,0,0,10; $script:Hi=180,165,180,180,180,73
function Connect-Arm([string]$Port='COM11'){ $script:sp=[System.IO.Ports.SerialPort]::new($Port,9600); $sp.DtrEnable=$false; $sp.RtsEnable=$false; $sp.ReadTimeout=300; $sp.Open()
  foreach($b in 38400,9600){ $sp.BaudRate=$b; $sp.DiscardInBuffer(); try{ [void](Stop-Arm); return }catch{} }; $sp.Dispose(); throw "No valid reply from arm" } # older firmware uses 9600
function Disconnect-Arm { if($script:sp){$sp.Dispose()} }
function Send-Packet([int]$Power,[double[]]$Deg){
  $b=[byte[]]::new(15); $b[0]=0xA5; $b[1]=$Power
  for($i=0;$i -lt 6;$i++){ $t=[int](1088+$Deg[$i]*3712/180); $b[2+2*$i]=$t -band 255; $b[3+2*$i]=$t -shr 8 }
  $x=0; for($i=0;$i -lt 14;$i++){$x=$x -bxor $b[$i]}; $b[14]=$x
  for($try=0;$try -lt 3;$try++){
    try { $sp.DiscardInBuffer(); $sp.Write($b,0,15); $r=[byte[]]::new(15); $o=0; while($o -lt 15){$o+=$sp.Read($r,$o,15-$o)}
      $x=0; foreach($v in $r){$x=$x -bxor $v}; if($r[0] -ne 0x5A -or $x -ne 0){throw 'bad reply'}
      return [pscustomobject]@{Power=[int]($r[1] -band 15); Deg=[double[]](0..5|ForEach-Object{[math]::Round((($r[2+2*$_]+256*$r[3+2*$_])-1088)*180/3712,1)})}
    } catch { $sp.Write([byte[]]::new(15),0,15); Start-Sleep -Milliseconds 60 }
  }
  throw 'No valid reply from arm'
}
function Stop-Arm { Send-Packet 3 (90,90,90,90,90,45) }     # freeze and hold; also returns the state
function Disable-Arm { Send-Packet 0 (90,90,90,90,90,45) }  # cuts servo power: the arm sags
function Test-Pose([double[]]$d){ # approximate heights: elbow, wrist and fingertips must stay 40 mm above the table
  for($i=0;$i -lt 6;$i++){ if($d[$i] -lt $Lo[$i] -or $d[$i] -gt $Hi[$i]){ throw "$($Names[$i]) $($d[$i]) is outside $($Lo[$i])..$($Hi[$i])" } }
  $z=71.5;$a=0; foreach($j in @(1,125),@(2,125),@(3,192)){ $a+=($d[$j[0]]-90)*[math]::PI/180; $z+=$j[1]*[math]::Cos($a); if($z -lt 40){throw "Pose too close to table ($([int]$z) mm)"} } }
function Enable-Arm([double[]]$Pose=(90,90,90,90,90,45)){ # 8 s soft start into $Pose
  Test-Pose $Pose; $st=Stop-Arm; if($st.Power -ne 0){throw 'Already powered'}
  [void](Send-Packet 0 $Pose); Start-Sleep -Milliseconds 100; [void](Send-Packet 1 $Pose); Start-Sleep 8; Send-Packet 2 $Pose }
function Move-Arm([double]$Base=-1,[double]$Shoulder=-1,[double]$Elbow=-1,[double]$WristPitch=-1,[double]$WristRoll=-1,[double]$Gripper=-1,[double]$Speed=10){
  $Speed=[math]::Clamp($Speed,2,18); $st=Stop-Arm; if($st.Power -ne 2){throw 'Arm is not powered'}
  $from=$st.Deg; $to=[double[]]$from.Clone(); $in=$Base,$Shoulder,$Elbow,$WristPitch,$WristRoll,$Gripper
  $far=0; for($i=0;$i -lt 6;$i++){ if($in[$i] -ge 0){$to[$i]=$in[$i]}; $far=[math]::Max($far,[math]::Abs($to[$i]-$from[$i])) }
  $n=[math]::Max(1,[int]($far/$Speed*10)); $path=for($k=1;$k -le $n;$k++){ ,([double[]](0..5|ForEach-Object{$from[$_]+($to[$_]-$from[$_])*$k/$n})) }
  foreach($p in $path){Test-Pose $p}
  try { foreach($p in $path){ [void](Send-Packet 2 $p); Start-Sleep -Milliseconds 65 }; $done=$true } finally { if(-not $done){ [void](Stop-Arm) } }
  Start-Sleep -Milliseconds 400; Stop-Arm }
