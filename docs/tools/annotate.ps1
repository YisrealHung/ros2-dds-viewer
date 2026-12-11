# Draws manual annotations (boxes, letter badges, notes, arrows) on screenshots.
#
#   powershell -NoProfile -File docs\tools\annotate.ps1 docs\tools\annotations.json
#
# Spec: a JSON array of { "src", "out", "crop"?: [x,y,w,h], "items": [...] }.
# Item types (coordinates are pixels in the source image):
#   { "t": "box",  "r": [x,y,w,h], "b": "A", "bp": "r|l|t|b|in" }   box + badge (badge optional)
#                                                    "bxy": [x,y] places the badge explicitly
#   { "t": "note", "p": [x,y], "text": "...", "to": [x,y] }        text label, optional arrow to a point
#   { "t": "arrow", "from": [x,y], "to": [x,y] }
param([Parameter(Mandatory)] [string] $Spec)

Add-Type -AssemblyName System.Drawing
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$specs = Get-Content -Raw -Encoding UTF8 $Spec | ConvertFrom-Json

$accent = [System.Drawing.Color]::FromArgb(255, 255, 122, 0)
$noteBg = [System.Drawing.Color]::FromArgb(235, 24, 24, 28)
$font = New-Object System.Drawing.Font("Microsoft JhengHei UI", 13, [System.Drawing.FontStyle]::Bold, [System.Drawing.GraphicsUnit]::Pixel)
$badgeFont = New-Object System.Drawing.Font("Segoe UI", 14, [System.Drawing.FontStyle]::Bold, [System.Drawing.GraphicsUnit]::Pixel)

function New-RoundRect([float]$x, [float]$y, [float]$w, [float]$h, [float]$r) {
    $p = New-Object System.Drawing.Drawing2D.GraphicsPath
    $d = 2 * $r
    $p.AddArc($x, $y, $d, $d, 180, 90); $p.AddArc($x + $w - $d, $y, $d, $d, 270, 90)
    $p.AddArc($x + $w - $d, $y + $h - $d, $d, $d, 0, 90); $p.AddArc($x, $y + $h - $d, $d, $d, 90, 90)
    $p.CloseFigure(); return $p
}

function Draw-Arrow($g, [float]$x1, [float]$y1, [float]$x2, [float]$y2) {
    $pen = New-Object System.Drawing.Pen($accent, 3)
    $pen.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap(4, 5)
    $g.DrawLine($pen, $x1, $y1, $x2, $y2); $pen.Dispose()
}

function Draw-Badge($g, [float]$cx, [float]$cy, [string]$label) {
    $r = 13
    $g.FillEllipse((New-Object System.Drawing.SolidBrush($accent)), $cx - $r, $cy - $r, 2 * $r, 2 * $r)
    $g.DrawEllipse((New-Object System.Drawing.Pen([System.Drawing.Color]::White, 2)), $cx - $r, $cy - $r, 2 * $r, 2 * $r)
    $sf = New-Object System.Drawing.StringFormat; $sf.Alignment = 'Center'; $sf.LineAlignment = 'Center'
    $g.DrawString($label, $badgeFont, [System.Drawing.Brushes]::White, (New-Object System.Drawing.RectangleF(($cx - $r), ($cy - $r + 1), (2 * $r), (2 * $r))), $sf)
}

foreach ($s in $specs) {
    $src = Join-Path $root $s.src
    $img = [System.Drawing.Image]::FromFile($src)
    $bmp = New-Object System.Drawing.Bitmap($img.Width, $img.Height)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.DrawImage($img, 0, 0, $img.Width, $img.Height); $img.Dispose()
    $g.SmoothingMode = 'AntiAlias'; $g.TextRenderingHint = 'AntiAliasGridFit'

    foreach ($it in $s.items) {
        switch ($it.t) {
            'box' {
                $x, $y, $w, $h = $it.r
                $path = New-RoundRect $x $y $w $h 5
                $g.DrawPath((New-Object System.Drawing.Pen($accent, 3)), $path)
                if ($it.b) {
                    $bp = if ($it.bp) { $it.bp } else { 'r' }
                    switch ($bp) {
                        'r'  { $cx = $x + $w + 17; $cy = $y + $h / 2 }
                        'l'  { $cx = $x - 17;      $cy = $y + $h / 2 }
                        't'  { $cx = $x + 14;      $cy = $y - 15 }
                        'b'  { $cx = $x + 14;      $cy = $y + $h + 15 }
                        'in' { $cx = $x + $w - 16; $cy = $y + 16 }
                    }
                    if ($it.bxy) { $cx, $cy = $it.bxy }
                    Draw-Badge $g $cx $cy $it.b
                }
            }
            'note' {
                $x, $y = $it.p
                $size = $g.MeasureString($it.text, $font)
                $pad = 7
                $rect = New-Object System.Drawing.RectangleF($x, $y, ($size.Width + 2 * $pad), ($size.Height + 2 * $pad - 2))
                if ($it.to) {
                    $tx, $ty = $it.to
                    $sx = [Math]::Max($rect.Left, [Math]::Min($tx, $rect.Right))
                    $sy = [Math]::Max($rect.Top, [Math]::Min($ty, $rect.Bottom))
                    Draw-Arrow $g $sx $sy $tx $ty
                }
                $path = New-RoundRect $rect.X $rect.Y $rect.Width $rect.Height 6
                $g.FillPath((New-Object System.Drawing.SolidBrush($noteBg)), $path)
                $g.DrawPath((New-Object System.Drawing.Pen($accent, 2)), $path)
                $g.DrawString($it.text, $font, [System.Drawing.Brushes]::White, ($x + $pad), ($y + $pad))
            }
            'arrow' { Draw-Arrow $g $it.from[0] $it.from[1] $it.to[0] $it.to[1] }
        }
    }

    $out = Join-Path $root $s.out
    New-Item -ItemType Directory -Force (Split-Path $out) | Out-Null
    if ($s.crop) {
        $cx, $cy, $cw, $ch = $s.crop
        $c = $bmp.Clone((New-Object System.Drawing.Rectangle($cx, $cy, $cw, $ch)), $bmp.PixelFormat)
        $c.Save($out, [System.Drawing.Imaging.ImageFormat]::Png); $c.Dispose()
    } else {
        $bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
    }
    $g.Dispose(); $bmp.Dispose()
    "wrote $($s.out)"
}
