# Draws the app icon (a navigation pin on a grid map) and writes
# assets/icon.ico (16-256 px, embedded in the exe by build.rs) and
# assets/icon.png (256 px, the window icon). Shapes are drawn in a 256x256
# design space and scaled.
#   powershell -NoProfile -File assets\draw_icon.ps1             # C1, the icon in use
#   powershell -NoProfile -File assets\draw_icon.ps1 -Options    # also compare all colour schemes
param([string]$Palette = 'C1', [switch]$Options)
Add-Type -AssemblyName System.Drawing
$ErrorActionPreference = 'Stop'
$out = $PSScriptRoot

function C([int]$r, [int]$g, [int]$b, [int]$a = 255) { [System.Drawing.Color]::FromArgb($a, $r, $g, $b) }
function P($x, $y) { New-Object System.Drawing.PointF ([single]$x), ([single]$y) }

# Colour schemes: background gradient, grid, path dots, pin gradient, the
# pin's hole, the arrow in the hole, and the outline of the rounded square.
$palettes = [ordered]@{
    C0 = @{ name = '原版 藍';  bgTop = (C 24 32 52);    bgBottom = (C 12 16 26);    grid = (C 0 210 255 55);   path = (C 70 225 120)
            pinTop = (C 40 225 255);  pinBottom = (C 0 120 210);  hole = (C 14 22 36);    arrow = (C 240 245 255); border = (C 255 255 255 40) }
    C1 = @{ name = '琥珀 橘';  bgTop = (C 40 34 32);    bgBottom = (C 18 15 14);    grid = (C 255 170 90 45);  path = (C 0 210 255)
            pinTop = (C 255 184 64);  pinBottom = (C 238 88 36);  hole = (C 30 22 20);    arrow = (C 255 250 240); border = (C 255 255 255 40) }
    C2 = @{ name = '翡翠 綠';  bgTop = (C 16 44 42);    bgBottom = (C 8 20 22);     grid = (C 70 225 160 50);  path = (C 255 215 0)
            pinTop = (C 96 240 156);  pinBottom = (C 0 156 110);  hole = (C 10 30 28);    arrow = (C 240 255 248); border = (C 255 255 255 40) }
    C3 = @{ name = '淺色 藍';  bgTop = (C 252 253 255); bgBottom = (C 218 228 242); grid = (C 40 90 160 40);   path = (C 36 180 100)
            pinTop = (C 70 150 255);  pinBottom = (C 24 72 204);  hole = (C 255 255 255); arrow = (C 24 72 204);   border = (C 20 40 80 50) }
    C4 = @{ name = '霓虹 紫';  bgTop = (C 38 26 68);    bgBottom = (C 16 12 32);    grid = (C 180 130 255 50); path = (C 0 210 255)
            pinTop = (C 255 112 200); pinBottom = (C 136 72 255); hole = (C 24 16 44);    arrow = (C 255 245 255); border = (C 255 255 255 40) }
    C5 = @{ name = '工業 黃';  bgTop = (C 32 32 34);    bgBottom = (C 12 12 14);    grid = (C 255 215 0 40);   path = (C 240 240 240)
            pinTop = (C 255 224 64);  pinBottom = (C 255 160 0);  hole = (C 22 22 24);    arrow = (C 255 255 255); border = (C 255 255 255 40) }
}

function RoundRect([single]$x, [single]$y, [single]$w, [single]$h, [single]$r) {
    $p = New-Object System.Drawing.Drawing2D.GraphicsPath
    $d = $r * 2
    $p.AddArc($x, $y, $d, $d, 180, 90)
    $p.AddArc($x + $w - $d, $y, $d, $d, 270, 90)
    $p.AddArc($x + $w - $d, $y + $h - $d, $d, $d, 0, 90)
    $p.AddArc($x, $y + $h - $d, $d, $d, 90, 90)
    $p.CloseFigure()
    $p
}

function Arrow($g, $color, [single]$x, [single]$y, [single]$len, [single]$deg, [single]$width) {
    $a = $deg * [math]::PI / 180
    $tip = P ($x + [math]::Cos($a) * $len) ($y - [math]::Sin($a) * $len)
    $pen = New-Object System.Drawing.Pen $color, $width
    $pen.StartCap = 'Round'
    $g.DrawLine($pen, (P $x $y), $tip)
    $h = $width * 2.6
    $l = P ($tip.X - [math]::Cos($a - 0.5) * $h) ($tip.Y + [math]::Sin($a - 0.5) * $h)
    $r = P ($tip.X - [math]::Cos($a + 0.5) * $h) ($tip.Y + [math]::Sin($a + 0.5) * $h)
    $g.FillPolygon((New-Object System.Drawing.SolidBrush $color), [System.Drawing.PointF[]]@($tip, $l, $r))
}

# A navigation pin standing on a grid map, with the path that led there.
function Draw-Pin($g, $pal) {
    $square = RoundRect 8 8 240 240 48
    $bg = New-Object System.Drawing.Drawing2D.LinearGradientBrush (P 0 8), (P 0 248), $pal.bgTop, $pal.bgBottom
    $g.FillPath($bg, $square)
    $g.SetClip($square)
    $grid = New-Object System.Drawing.Pen $pal.grid, 2
    for ($v = 40; $v -le 216; $v += 32) { $g.DrawLine($grid, $v, 8, $v, 248); $g.DrawLine($grid, 8, $v, 248, $v) }
    $g.ResetClip()
    $g.DrawPath((New-Object System.Drawing.Pen $pal.border, 2), $square)
    $dots = New-Object System.Drawing.Pen $pal.path, 9
    $dots.DashStyle = 'Dot'; $dots.DashCap = 'Round'
    $g.DrawBezier($dots, (P 62 198), (P 76 150), (P 120 214), (P 128 190))
    $g.FillEllipse((New-Object System.Drawing.SolidBrush (C 0 0 0 70)), 100, 190, 56, 16)
    $pin = New-Object System.Drawing.Drawing2D.GraphicsPath
    $pin.AddArc(76, 34, 104, 104, 150, 240)
    $pin.AddLine((P 173 112), (P 128 196))
    $pin.CloseFigure()
    $fill = New-Object System.Drawing.Drawing2D.LinearGradientBrush (P 0 34), (P 0 196), $pal.pinTop, $pal.pinBottom
    $g.FillPath($fill, $pin)
    $g.FillEllipse((New-Object System.Drawing.SolidBrush $pal.hole), 100, 58, 56, 56)
    Arrow $g $pal.arrow 116 100 34 45 7
}

function Render($pal, [int]$size) {
    $bmp = New-Object System.Drawing.Bitmap $size, $size, ([System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = 'AntiAlias'
    $g.PixelOffsetMode = 'HighQuality'
    $g.ScaleTransform($size / 256.0, $size / 256.0)
    Draw-Pin $g $pal
    $g.Dispose()
    $bmp
}

function PngBytes($bmp) {
    $ms = New-Object System.IO.MemoryStream
    $bmp.Save($ms, [System.Drawing.Imaging.ImageFormat]::Png)
    , $ms.ToArray()
}

# .ico with PNG-compressed images (supported since Windows Vista).
function Write-Ico($pal, [string]$path) {
    $sizes = 16, 24, 32, 48, 64, 128, 256
    $images = foreach ($s in $sizes) { , (PngBytes (Render $pal $s)) }
    $ms = New-Object System.IO.MemoryStream
    $w = New-Object System.IO.BinaryWriter $ms
    $w.Write([uint16]0); $w.Write([uint16]1); $w.Write([uint16]$sizes.Count)
    $offset = 6 + 16 * $sizes.Count
    for ($i = 0; $i -lt $sizes.Count; $i++) {
        $dim = if ($sizes[$i] -ge 256) { 0 } else { $sizes[$i] }
        $w.Write([byte]$dim); $w.Write([byte]$dim); $w.Write([byte]0); $w.Write([byte]0)
        $w.Write([uint16]1); $w.Write([uint16]32)
        $w.Write([uint32]$images[$i].Length); $w.Write([uint32]$offset)
        $offset += $images[$i].Length
    }
    foreach ($img in $images) { $w.Write($img) }
    $w.Flush()
    [System.IO.File]::WriteAllBytes($path, $ms.ToArray())
}

$pal = $palettes[$Palette]
if (-not $pal) { throw "unknown palette $Palette" }
Write-Ico $pal "$out\icon.ico"
(Render $pal 256).Save("$out\icon.png", [System.Drawing.Imaging.ImageFormat]::Png)
"wrote icon.ico and icon.png ($Palette $($pal.name))"
if (-not $Options) { return }

$out = Join-Path $PSScriptRoot 'icon-options'
New-Item -ItemType Directory -Force $out | Out-Null

# Comparison sheet: two columns; each cell shows the 256 px icon and the
# 48/32/16 px versions on a dark and a light strip.
$font = New-Object System.Drawing.Font 'Microsoft JhengHei UI', 18, ([System.Drawing.FontStyle]::Bold)
$cellW = 520; $cellH = 330
$sheet = New-Object System.Drawing.Bitmap ($cellW * 2), ($cellH * 3)
$g = [System.Drawing.Graphics]::FromImage($sheet)
$g.Clear((C 245 246 248))
$g.TextRenderingHint = 'AntiAlias'
$i = 0
foreach ($k in $palettes.Keys) {
    $pal = $palettes[$k]
    $x0 = ($i % 2) * $cellW; $y0 = [math]::Floor($i / 2) * $cellH
    $g.DrawString("$k  $($pal.name)", $font, (New-Object System.Drawing.SolidBrush (C 30 30 30)), $x0 + 20, $y0 + 14)
    $g.DrawImage((Render $pal 256), $x0 + 20, $y0 + 56, 256, 256)
    $row = 0
    foreach ($strip in (C 32 32 32), (C 255 255 255)) {
        $sy = $y0 + 70 + $row * 125
        $g.FillRectangle((New-Object System.Drawing.SolidBrush $strip), $x0 + 300, $sy, 200, 105)
        $x = $x0 + 314
        foreach ($s in 48, 32, 16) {
            $g.DrawImage((Render $pal $s), $x, $sy + 52 - $s / 2, $s, $s)
            $x += $s + 30
        }
        $row++
    }
    $i++
}
$sheet.Save("$out\comparison.png")
"wrote $($palettes.Count) colour variants and comparison.png to $out"
