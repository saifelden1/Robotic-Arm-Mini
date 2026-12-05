# First-time setup for the source-folder Windows distribution.
$ErrorActionPreference = 'Stop'
$projectFolder = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$venvFolder = Join-Path $projectFolder '.venv'
$venvPython = Join-Path $venvFolder 'Scripts\python.exe'

function Find-ArmPython {
    # Registry paths also work immediately after installation, before PATH refresh.
    $candidates = @()
    foreach ($registryRoot in @('HKCU:\Software\Python\PythonCore', 'HKLM:\Software\Python\PythonCore', 'HKLM:\Software\WOW6432Node\Python\PythonCore')) {
        if (Test-Path $registryRoot) {
            foreach ($entry in Get-ChildItem $registryRoot) {
                $installKey = Join-Path $entry.PSPath 'InstallPath'
                if (Test-Path $installKey) {
                    $properties = Get-ItemProperty $installKey
                    if ($properties.executablePath) { $candidates += $properties.executablePath }
                    $directory = (Get-Item $installKey).GetValue('')
                    if ($directory) { $candidates += (Join-Path $directory 'python.exe') }
                }
            }
        }
    }
    foreach ($name in @('python.exe', 'python3.exe')) {
        $command = Get-Command $name -ErrorAction SilentlyContinue
        if ($command -and $command.Source -notlike '*\WindowsApps\*') { $candidates += $command.Source }
    }
    foreach ($candidate in ($candidates | Select-Object -Unique)) {
        if (-not (Test-Path -LiteralPath $candidate)) { continue }
        try {
            & $candidate -c 'import sys, tkinter, venv, ensurepip; sys.exit(0 if (3,10) <= sys.version_info[:2] < (3,15) else 1)' 2>$null
            if ($LASTEXITCODE -eq 0) { return $candidate }
        } catch { continue }
    }
    return $null
}

try {
    Set-Location -LiteralPath $projectFolder
    if (-not (Test-Path 'coding\gui\arm_gui.py') -or -not (Test-Path 'coding\gui\calibration.json')) {
        throw 'Extract or clone the complete project first. The GUI and calibration file must be under coding\gui.'
    }
    Write-Host '[1/3] Checking Python with Tkinter...'
    $pythonExecutable = Find-ArmPython
    if (-not $pythonExecutable) {
        $winget = Get-Command winget.exe -ErrorAction SilentlyContinue
        if (-not $winget) {
            Start-Process 'https://www.python.org/downloads/windows/'
            throw 'WinGet is unavailable. Install Python 3.13 (including pip and Tcl/Tk) from the official page just opened, then run RunFirst.bat again.'
        }
        Write-Host 'Installing Python 3.13 through Windows Package Manager...'
        & $winget.Source install --id Python.Python.3.13 --exact --source winget --scope user --accept-package-agreements --accept-source-agreements
        if ($LASTEXITCODE -ne 0) { throw 'Python installation failed or was cancelled. Read the WinGet output, install Python 3.13 if necessary, then rerun setup.' }
        $pythonExecutable = Find-ArmPython
        if (-not $pythonExecutable) { throw 'Python was installed but could not be located with Tkinter. Close this window and rerun RunFirst.bat. If it still fails, repair Python with Tcl/Tk enabled.' }
    }
    Write-Host "Using $pythonExecutable"
    Write-Host '[2/3] Preparing the local Python environment and PySerial...'
    if (-not (Test-Path -LiteralPath $venvPython)) {
        & $pythonExecutable -m venv $venvFolder
        if ($LASTEXITCODE -ne 0) { throw 'Could not create .venv. Extract the folder into Documents, where your account can write files.' }
    }
    & $venvPython -m pip install -r (Join-Path $projectFolder 'requirements.txt')
    if ($LASTEXITCODE -ne 0) { throw 'PySerial installation failed. Check your internet connection and rerun RunFirst.bat.' }
    & $venvPython -c 'import tkinter, serial, serial.tools.list_ports'
    if ($LASTEXITCODE -ne 0) { throw 'Python dependencies could not be loaded. Read the error above.' }

    Write-Host '[3/3] Checking USB serial connections. Connect the Arduino now.'
    & $venvPython -m serial.tools.list_ports -v
    # A USB driver is separate from PySerial. Only suggest a vendor after matching VID.
    try {
        $usbDevices = @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.PNPDeviceID -like 'USB\*' })
        $problemDevices = @($usbDevices | Where-Object { $_.ConfigManagerErrorCode -ne 0 -and $_.PNPDeviceID -match 'VID_(1A86|10C4|0403|2341|2A03)' })
        if ($problemDevices.Count -gt 0) {
            foreach ($device in $problemDevices) {
                Write-Host "USB device needs attention: $($device.Name) [$($device.PNPDeviceID)]" -ForegroundColor Yellow
                if ($device.PNPDeviceID -match 'VID_1A86') {
                    $driverPage = 'https://www.wch.cn/downloads/CH341SER_EXE.html'
                } elseif ($device.PNPDeviceID -match 'VID_10C4') {
                    $driverPage = 'https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers'
                } elseif ($device.PNPDeviceID -match 'VID_0403') {
                    $driverPage = 'https://ftdichip.com/drivers/vcp-drivers/'
                } else {
                    $driverPage = 'https://support.arduino.cc/hc/en-us/articles/360016420100-Windows-Device-Manager-shows-a-warning-sign-under-my-device'
                }
                Write-Host "Official driver/help page: $driverPage"
                Write-Host 'Check the exact device model on that page before installing its signed driver.'
                Start-Process $driverPage
            }
            Start-Process devmgmt.msc
            Write-Host 'Finish the driver installation, unplug/reconnect the Arduino, then rerun RunFirst.bat.' -ForegroundColor Yellow
            exit 2
        }
    } catch {
        Write-Host 'Automatic USB driver inspection was unavailable. If no COM port appears, check Device Manager.' -ForegroundColor Yellow
    }
    Write-Host ''
    Write-Host 'GUI dependencies are ready. Double-click RunGUI.exe or RunGUI.bat to open the GUI.' -ForegroundColor Green
    Write-Host 'Select the Arduino COM port and 115200 baud, then Connect.'
    Write-Host 'If no port appeared: check the USB data cable and Device Manager. A disconnected board cannot be checked for missing drivers.'
    Write-Host 'Setup does not upload firmware. Use the supplied flashed controller or flash the firmware separately.'
} catch {
    Write-Host "Setup stopped: $($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
