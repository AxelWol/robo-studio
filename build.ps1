# Assembles firmware.asm into firmware.bin (1024 bytes, 4 flash pages).
$ErrorActionPreference='Stop'
$src=Get-Content "$PSScriptRoot/firmware.asm" -Raw
# Pulse code per joint: base D11=PB5, shoulder D10=PB4, elbow D9=PH6, wrist pitch D6=PH3, wrist roll D5=PE3, gripper D3=PE5
$pins=@(@('B',5),@('B',4),@('H',6),@('H',3),@('E',3),@('E',5)); $p=''
for($i=0;$i -lt 6;$i++){ $port,$bit=$pins[$i]; $a=0x200+2*$i
  if($port -eq 'H'){ $on=" lds r16,0x102`n ori r16,$(1 -shl $bit)`n sts 0x102,r16"; $off=" lds r16,0x102`n andi r16,$(255 -bxor (1 -shl $bit))`n sts 0x102,r16" }
  else { $io= $port -eq 'B' ? 5 : 14; $on=" sbi $io,$bit"; $off=" cbi $io,$bit" }
  # Bytes are received during a pulse too, except in its last 256 us, so that its end stays exact.
  $p+=" lds r6,$a`n lds r7,$($a+1)`n lds r4,0x94`n lds r5,0x95`n$on`nq${i}:`n lds r16,0x94`n lds r17,0x95`n sub r16,r4`n sbc r17,r5`n mov r18,r6`n mov r19,r7`n sub r18,r16`n sbc r19,r17`n cpi r19,2`n brlo w$i`n rcall rxpoll`n rjmp q$i`nw${i}:`n lds r16,0x94`n lds r17,0x95`n sub r16,r4`n sbc r17,r5`n cp r16,r6`n cpc r17,r7`n brlo w$i`n$off`n rcall rxpoll`n" }
$lines=$src.Replace('%PULSES%',$p) -split "`r?`n" | ForEach-Object { ($_ -replace ';.*','').Trim() } | Where-Object { $_ }
$RR=@{add=0x0C00;adc=0x1C00;sub=0x1800;sbc=0x0800;cp=0x1400;cpc=0x0400;eor=0x2400;mov=0x2C00}
$IM=@{ldi=0xE000;cpi=0x3000;ori=0x6000;andi=0x7000}
$BR=@{brlo=0xF000;breq=0xF001;brmi=0xF002;brsh=0xF400;brne=0xF401;brge=0xF404}
$lab=@{}; $pc=0
foreach($l in $lines){ if($l -match '^(\w+):$'){ if($lab.ContainsKey($Matches[1])){throw "dup $l"}; $lab[$Matches[1]]=$pc } else { $pc+= ($l -match '^(lds|sts) ') ? 2 : 1 } }
function Get-RegNo($s){ if($s -notmatch '^r(\d+)$'){throw "reg $s"}; [int]$Matches[1] }
function Get-Val($s){ if($s -match '^lo\((\w+)\)$'){ return ($lab[$Matches[1]]*2) -band 255 }; if($s -match '^hi\((\w+)\)$'){ return ($lab[$Matches[1]]*2) -shr 8 }; [int]$s }
function Get-Disp($op,$d,$q){ $op -bor ($d -shl 4) -bor ($q -band 7) -bor (($q -band 0x18) -shl 7) -bor (($q -band 0x20) -shl 8) }
function Enc($l,$pc){
  $op,$rest=$l -split '\s+',2; $a=@(); if($rest){$a=$rest -split ','}
  if($RR.ContainsKey($op)){ $d=Get-RegNo $a[0];$r=Get-RegNo $a[1]; return $RR[$op] -bor (($r -band 16) -shl 5) -bor ($d -shl 4) -bor ($r -band 15) }
  if($IM.ContainsKey($op)){ $d=Get-RegNo $a[0];$k=Get-Val $a[1]; if($d -lt 16 -or $k -lt 0 -or $k -gt 255){throw $l}; return $IM[$op] -bor (($k -band 0xF0) -shl 4) -bor (($d-16) -shl 4) -bor ($k -band 15) }
  if($BR.ContainsKey($op)){ if(-not $lab.ContainsKey($a[0])){throw $l}; $k=$lab[$a[0]]-$pc-1; if($k -lt -64 -or $k -gt 63){throw "range $l"}; return $BR[$op] -bor (($k -band 127) -shl 3) }
  switch($op){
    'cli'{return 0x94F8} 'ret'{return 0x9508} '.dw'{return [int]$a[0]}
    'clr'{return Enc "eor $($a[0]),$($a[0])" $pc}
    'tst'{$d=Get-RegNo $a[0]; return 0x2000 -bor (($d -band 16) -shl 5) -bor ($d -shl 4) -bor ($d -band 15)}
    'inc'{return 0x9403 -bor ((Get-RegNo $a[0]) -shl 4)} 'dec'{return 0x940A -bor ((Get-RegNo $a[0]) -shl 4)}
    'movw'{return 0x0100 -bor ((Get-RegNo $a[0])/2 -shl 4) -bor ((Get-RegNo $a[1])/2)}
    'out'{$io=Get-Val $a[0]; return 0xB800 -bor (($io -band 0x30) -shl 5) -bor ((Get-RegNo $a[1]) -shl 4) -bor ($io -band 15)}
    'cbi'{return 0x9800 -bor ((Get-Val $a[0]) -shl 3) -bor (Get-Val $a[1])} 'sbi'{return 0x9A00 -bor ((Get-Val $a[0]) -shl 3) -bor (Get-Val $a[1])}
    'sbrs'{return 0xFE00 -bor ((Get-RegNo $a[0]) -shl 4) -bor (Get-Val $a[1])}
    'lds'{return (0x9000 -bor ((Get-RegNo $a[0]) -shl 4)),(Get-Val $a[1])} 'sts'{return (0x9200 -bor ((Get-RegNo $a[1]) -shl 4)),(Get-Val $a[0])}
    'ldd'{return Get-Disp 0x8008 (Get-RegNo $a[0]) (Get-Val $a[1])} 'std'{return Get-Disp 0x8208 (Get-RegNo $a[1]) (Get-Val $a[0])}
    'ld'{$b= switch($a[1]){'X+'{0x900D}'Y+'{0x9009}default{throw $l}}; return $b -bor ((Get-RegNo $a[0]) -shl 4)}
    'st'{$b= switch($a[0]){'X'{0x920C}'X+'{0x920D}default{throw $l}}; return $b -bor ((Get-RegNo $a[1]) -shl 4)}
    'lpm'{return 0x9005 -bor ((Get-RegNo $a[0]) -shl 4)}
    'adiw'{$k=Get-Val $a[1]; return 0x9600 -bor (($k -band 0x30) -shl 2) -bor ((((Get-RegNo $a[0])-24)/2) -shl 4) -bor ($k -band 15)}
    {$_ -in 'rjmp','rcall'}{ if(-not $lab.ContainsKey($a[0])){throw $l}; $k=$lab[$a[0]]-$pc-1; return ($op -eq 'rjmp' ? 0xC000 : 0xD000) -bor ($k -band 0xFFF)}
  }
  throw "unknown: $l"
}
# Encoder checks against known AVR opcodes
$known=[ordered]@{'ldi r16,0x21'=0xE201;'out 0x3E,r16'=0xBF0E;'out 0x3D,r16'=0xBF0D;'clr r1'=0x2411;'movw r24,r26'=0x01CD;'lpm r16,Z+'=0x9105;'adiw r28,1'=0x9621;'st X+,r24'=0x938D;'ld r24,Y+'=0x9189;'ldd r24,1'=0x8189;'std 1,r24'=0x8389;'sbrs r16,5'=0xFF05;'cp r24,r16'=0x1780;'cpc r25,r1'=0x0591;'add r24,r26'=0x0F8A;'adc r25,r27'=0x1F9B;'sbi 0x05,5'=0x9A2D;'cbi 0x05,5'=0x982D;'dec r17'=0x951A;'tst r16'=0x2300;'ldd r26,12'=0x85AC}
foreach($k in $known.Keys){ $e=Enc $k 0; if($e -ne $known[$k]){ throw ("{0}: {1:X4} expected {2:X4}" -f $k,$e,$known[$k]) } }
$words=[Collections.Generic.List[int]]::new()
foreach($l in $lines){ if($l -match ':$'){continue}; foreach($x in @(Enc $l $words.Count)){ $words.Add($x) } }
if($words.Count -ne $pc -or $pc -gt 512){throw "size $($words.Count)/$pc"}
$bin=[byte[]]::new(1024); [Array]::Fill($bin,[byte]255)
for($i=0;$i -lt $words.Count;$i++){ $bin[2*$i]=$words[$i] -band 255; $bin[2*$i+1]=$words[$i] -shr 8 }
[IO.File]::WriteAllBytes("$PSScriptRoot/firmware.bin",$bin)
"Assembled $($words.Count*2) bytes; $($known.Count) opcode checks passed"
