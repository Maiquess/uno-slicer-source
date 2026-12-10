# Regenerates the Windows package icons from the application's master PNG.
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
$repoRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$source = [System.Drawing.Bitmap]::new((Join-Path $repoRoot 'resources\images\UnoSlicer.png'))
$sizes = [ordered]@{
    'Square150x150Logo.png' = 150
    'Square44x44Logo.png' = 44
    'Square44x44Logo.targetsize-44_altform-unplated.png' = 44
    'StoreLogo.png' = 50
}
try {
    foreach ($name in $sizes.Keys) {
        $size = $sizes[$name]
        $icon = [System.Drawing.Bitmap]::new($size, $size, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
        $graphics = [System.Drawing.Graphics]::FromImage($icon)
        try {
            $graphics.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
            $graphics.DrawImage($source, 0, 0, $size, $size)
            $icon.Save((Join-Path $PSScriptRoot "assets\$name"), [System.Drawing.Imaging.ImageFormat]::Png)
        } finally {
            $graphics.Dispose()
            $icon.Dispose()
        }
    }
} finally {
    $source.Dispose()
}
