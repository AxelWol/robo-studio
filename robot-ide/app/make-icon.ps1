# Draws the app icon in every size Windows uses and writes icon.ico. Each size is drawn for itself, so small ones stay sharp.
# -Preview also writes a picture with all sizes to the given file.
param([string]$Preview)
$ErrorActionPreference='Stop'
Add-Type -AssemblyName System.Drawing
$sizes=16,20,24,28,30,32,36,40,48,60,64,72,80,96,128,256

function New-Icon([int]$n){
  $k=8*$n                              # drawn 8 times larger, then reduced
  $big=[Drawing.Bitmap]::new($k,$k); $g=[Drawing.Graphics]::FromImage($big); $g.SmoothingMode='AntiAlias'; $g.ScaleTransform($k/32.0,$k/32.0)
  $small=$n -le 24                     # fewer, thicker parts
  $path=[Drawing.Drawing2D.GraphicsPath]::new(); $r=if($small){8}else{12}
  $path.AddArc(0,0,$r,$r,180,90); $path.AddArc(32-$r,0,$r,$r,270,90); $path.AddArc(32-$r,32-$r,$r,$r,0,90); $path.AddArc(0,32-$r,$r,$r,90,90); $path.CloseFigure()
  $back=[Drawing.Drawing2D.LinearGradientBrush]::new([Drawing.PointF]::new(0,-1),[Drawing.PointF]::new(0,33),[Drawing.Color]::FromArgb(52,68,90),[Drawing.Color]::FromArgb(20,27,38)); $g.FillPath($back,$path)
  $orange=[Drawing.Color]::FromArgb(255,112,48); $light=[Drawing.Color]::FromArgb(236,241,247)
  function Line($color,$width,[float[]]$xy){ $p=[Drawing.Pen]::new($color,$width); $p.StartCap='Round'; $p.EndCap='Round'; $p.LineJoin='Round'
    $pts=for($i=0;$i -lt $xy.Count;$i+=2){ [Drawing.PointF]::new($xy[$i],$xy[$i+1]) }; $g.DrawLines($p,[Drawing.PointF[]]$pts); $p.Dispose() }
  function Dot($color,$x,$y,$r){ $b=[Drawing.SolidBrush]::new($color); $g.FillEllipse($b,[float]($x-$r),[float]($y-$r),[float](2*$r),[float](2*$r)); $b.Dispose() }
  if($small){
    Line $light 4 6,27,18,27
    Line $light 2.6 19,18,19,14.5,27,14.5,27,18
    Line $orange 5 12,25,10,9,23,8,23,12
  } else {
    Line $light 3.4 6.2,26.6,17.8,26.6
    Line $light 1.9 19.6,17.8,19.6,14.6,26.4,14.6,26.4,17.8
    Line $orange 4.2 12,24.6,10,9.6,23,8,23,12.6
    $dark=[Drawing.Color]::FromArgb(30,39,53); foreach($p in @(12,23.6),@(10,9.6),@(23,8)){ Dot $dark $p[0] $p[1] 1.25 }
    $b=[Drawing.SolidBrush]::new([Drawing.Color]::FromArgb(250,190,60)); $g.FillRectangle($b,[float]20.6,[float]23.4,[float]4.8,[float]4.9); $b.Dispose()
  }
  $g.Dispose(); $back.Dispose(); $path.Dispose()
  $out=[Drawing.Bitmap]::new($n,$n); $g=[Drawing.Graphics]::FromImage($out); $g.InterpolationMode='HighQualityBicubic'; $g.PixelOffsetMode='HighQuality'; $g.CompositingMode='SourceCopy'
  $a=[Drawing.Imaging.ImageAttributes]::new(); $a.SetWrapMode('TileFlipXY'); $g.DrawImage($big,[Drawing.Rectangle]::new(0,0,$n,$n),0,0,$k,$k,'Pixel',$a)
  $g.Dispose(); $big.Dispose(); $out
}

# Up to 48 pixels as plain bitmaps, which every program can read, larger ones as PNG.
function ConvertTo-Entry($b){
  $n=$b.Width; $m=[IO.MemoryStream]::new()
  if($n -gt 48){ $b.Save($m,[Drawing.Imaging.ImageFormat]::Png) } else {
    $w=[IO.BinaryWriter]::new($m); $w.Write(40); $w.Write($n); $w.Write(2*$n); $w.Write([int16]1); $w.Write([int16]32); foreach($v in 0,0,0,0,0,0){ $w.Write([int]$v) }
    $mask=[IO.MemoryStream]::new(); $stride=4*[math]::Ceiling($n/32)
    for($y=$n-1;$y -ge 0;$y--){ $row=[byte[]]::new($stride)
      for($x=0;$x -lt $n;$x++){ $c=$b.GetPixel($x,$y); $w.Write($c.B); $w.Write($c.G); $w.Write($c.R); $w.Write($c.A); if($c.A -eq 0){ $row[$x -shr 3]=$row[$x -shr 3] -bor (0x80 -shr ($x -band 7)) } }
      $mask.Write($row,0,$stride) }
    $w.Write($mask.ToArray()); $w.Flush() }
  ,$m.ToArray()
}

$pictures=$sizes | ForEach-Object { New-Icon $_ }
$entries=$pictures | ForEach-Object { ConvertTo-Entry $_ }
$f=[IO.MemoryStream]::new(); $w=[IO.BinaryWriter]::new($f); $w.Write([int16]0); $w.Write([int16]1); $w.Write([int16]$sizes.Count); $at=6+16*$sizes.Count
for($i=0;$i -lt $sizes.Count;$i++){ $s=[byte]($sizes[$i] -band 255); $w.Write($s); $w.Write($s); $w.Write([int16]0); $w.Write([int16]1); $w.Write([int16]32); $w.Write([int]$entries[$i].Length); $w.Write([int]$at); $at+=$entries[$i].Length }
foreach($e in $entries){ $w.Write([byte[]]$e) }
[IO.File]::WriteAllBytes("$PSScriptRoot\icon.ico",$f.ToArray()); "icon.ico: $($sizes.Count) sizes, $($f.Length) bytes"

if($Preview){
  $o=[Drawing.Bitmap]::new(1150,560); $g=[Drawing.Graphics]::FromImage($o); $g.Clear([Drawing.Color]::White); $g.FillRectangle([Drawing.Brushes]::Black,0,280,1150,280)
  foreach($y in 10,290){ $x=10; foreach($p in $pictures){ $g.DrawImage($p,$x,$y,$p.Width,$p.Height); $x+=$p.Width+8 } }
  $g.InterpolationMode='NearestNeighbor'; $g.PixelOffsetMode='Half'; $x=10; foreach($i in 0,1,2,5,8){ $g.DrawImage($pictures[$i],$x,410,140,140); $g.DrawImage($pictures[$i],$x,130,140,140); $x+=150 }
  $o.Save($Preview); $g.Dispose(); $o.Dispose()
}
