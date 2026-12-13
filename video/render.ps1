# Renders the video cards to 1920x1080 PNG with headless Edge or Chrome.
#   powershell -ExecutionPolicy Bypass -File video\render.ps1
$browser = @(
  "${env:ProgramFiles(x86)}\Microsoft\Edge\Application\msedge.exe",
  "$env:ProgramFiles\Microsoft\Edge\Application\msedge.exe",
  "$env:ProgramFiles\Google\Chrome\Application\chrome.exe"
) | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $browser) { throw "Edge or Chrome not found" }

$dir = $PSScriptRoot
$profile = Join-Path $env:TEMP "qnx-card-render"
foreach ($card in "01_title", "02_architecture", "03_closing") {
  $html = Join-Path $dir "$card.html"
  $png  = Join-Path $dir "$card.png"
  $url  = "file:///" + ($html -replace '\\', '/')
  & $browser --headless=new --disable-gpu --hide-scrollbars --force-device-scale-factor=1 `
    --user-data-dir="$profile" --window-size=1920,1080 --virtual-time-budget=5000 `
    --screenshot="$png" $url | Out-Null
  Write-Output "$card.png"
}
