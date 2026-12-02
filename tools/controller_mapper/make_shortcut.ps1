# Creates "ESP32 Controller Mapper" shortcuts on the Desktop and in the Start menu.
# Run it again if you move this folder. Started by "Create Desktop Shortcut.bat".
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$app  = Join-Path $here 'controller_mapper.py'
$ico  = Join-Path $here 'controller_mapper.ico'

# pythonw = Python without a console window
$py = (Get-Command pythonw -ErrorAction SilentlyContinue).Source
if (-not $py) { $py = (Get-Command pyw -ErrorAction SilentlyContinue).Source }
if (-not $py) {
    Write-Host 'Python not found. Install Python 3 from python.org (tick "Add python.exe to PATH"), then run this again.'
    exit 1
}

$shell = New-Object -ComObject WScript.Shell
foreach ($dir in @([Environment]::GetFolderPath('Desktop'), [Environment]::GetFolderPath('Programs'))) {
    $lnk = $shell.CreateShortcut((Join-Path $dir 'ESP32 Controller Mapper.lnk'))
    $lnk.TargetPath       = $py
    $lnk.Arguments        = '"' + $app + '"'
    $lnk.WorkingDirectory = $here
    $lnk.Description      = 'Map, isolate and calibrate the gamepad for the ESP32 car'
    if (Test-Path $ico) { $lnk.IconLocation = "$ico,0" }
    $lnk.Save()
    Write-Host "Created: $($lnk.FullName)"
}
