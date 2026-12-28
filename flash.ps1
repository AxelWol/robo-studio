# Writes the first 1024 bytes of an image to the Mega through its bootloader, then verifies them.
#   .\flash.ps1 firmware.bin            install the control firmware
#   .\flash.ps1 demo_backup_flash.bin   put the original demo back (only these 4 pages were ever changed)
param([Parameter(Mandatory)][string]$Image,[string]$Port='COM11')
$ErrorActionPreference='Stop'
$d=[IO.File]::ReadAllBytes((Resolve-Path $Image).Path); if($d.Length -lt 1024){throw 'Image too small'}
$s=[System.IO.Ports.SerialPort]::new($Port,115200); $s.ReadTimeout=1000; $s.WriteTimeout=1000; $script:seq=0
function Read-Exact([int]$n){ $b=[byte[]]::new($n); $o=0; while($o -lt $n){ $o+=$s.Read($b,$o,$n-$o) }; ,$b }
function Invoke-Stk([byte[]]$body){
  $script:seq=($script:seq+1) -band 255
  $m=[byte[]](@(0x1B,$script:seq,($body.Length -shr 8),($body.Length -band 255),0x0E)+$body); $x=0; foreach($v in $m){$x=$x -bxor $v}
  $m=[byte[]]($m+[byte]$x); $s.Write($m,0,$m.Length)
  $h=Read-Exact 5; if($h[0] -ne 0x1B -or $h[4] -ne 0x0E -or $h[1] -ne $script:seq){throw 'Bad header'}
  $r=Read-Exact ($h[2]*256+$h[3]+1); $x=0; foreach($v in $h){$x=$x -bxor $v}; foreach($v in $r){$x=$x -bxor $v}
  if($x -ne 0){throw 'Checksum error'}; if($r[1] -ne 0){throw "Status $($r[1])"}; ,$r
}
try {
  $s.Open(); Start-Sleep -Milliseconds 100; $s.DtrEnable=$true; $s.RtsEnable=$true; Start-Sleep -Milliseconds 250; $s.DiscardInBuffer()
  $ok=$false; for($i=0;$i -lt 4 -and -not $ok;$i++){ try{ [void](Invoke-Stk ([byte[]]@(1))); $ok=$true }catch{ $s.DiscardInBuffer() } }
  if(-not $ok){throw 'No bootloader sync'}
  [void](Invoke-Stk ([byte[]]@(6,0x80,0,0,0)))
  for($p=0;$p -lt 1024;$p+=256){ [void](Invoke-Stk ([byte[]](@(0x13,1,0,0xC1,10,0x40,0x4C,0x20,0,0)+$d[$p..($p+255)]))) }
  [void](Invoke-Stk ([byte[]]@(6,0x80,0,0,0)))
  for($p=0;$p -lt 1024;$p+=256){ $r=Invoke-Stk ([byte[]]@(0x14,1,0,0x20)); for($i=0;$i -lt 256;$i++){ if($r[2+$i] -ne $d[$p+$i]){throw "Verify failed at $($p+$i)"} } }
  'Written and verified 1024 bytes'
} finally { try{[void](Invoke-Stk ([byte[]]@(0x11,1,1)))}catch{}; $s.Dispose() }
