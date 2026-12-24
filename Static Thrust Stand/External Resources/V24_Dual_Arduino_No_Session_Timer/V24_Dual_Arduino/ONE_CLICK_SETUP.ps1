param([ValidateSet('Run','BuildExe')][string]$Mode='Run')
$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
$Log=Join-Path $PSScriptRoot 'setup_log.txt'
$LogDir=Join-Path $PSScriptRoot '.setup_logs'
New-Item -Path $LogDir -ItemType Directory -Force | Out-Null
try { Start-Transcript -Path $Log -Append -ErrorAction Stop | Out-Null } catch {}
function Step([string]$s) { Write-Host "`n>>> $s" -ForegroundColor Cyan }
function Invoke-Native([string]$program,[string[]]$arguments,[switch]$Quiet) {
    $stamp=[guid]::NewGuid().ToString('N')
    $stdout=Join-Path $LogDir "$stamp.out.txt"
    $stderr=Join-Path $LogDir "$stamp.err.txt"
    try {
        # Start-Process does not quote ArgumentList array items automatically.
        # An unquoted Python -c script containing spaces used to fail Python detection.
        $quotedArgs = @($arguments | ForEach-Object {
            $a = [string]$_
            '"' + ($a -replace '"', '\"') + '"'
        })
        $p=Start-Process -FilePath $program -ArgumentList $quotedArgs -NoNewWindow -Wait -PassThru -RedirectStandardOutput $stdout -RedirectStandardError $stderr -ErrorAction Stop
        $code=$p.ExitCode
    } catch { return @{ ExitCode=99999; Output=$_.Exception.Message } }
    $text=''
    if (Test-Path $stdout) { $text += [IO.File]::ReadAllText($stdout) }
    if (Test-Path $stderr) { $text += "`n"+[IO.File]::ReadAllText($stderr) }
    if (!$Quiet -and $text.Trim()) { Write-Host $text }
    return @{ ExitCode=$code; Output=$text }
}
function Is-Python([string]$path) {
    if (!$path -or !(Test-Path -LiteralPath $path -PathType Leaf)) { return $false }
    $r=Invoke-Native $path @('-c','import sys; assert sys.version_info >= (3,10)') -Quiet
    return ($r.ExitCode -eq 0)
}
function Find-Python {
    $candidates=New-Object System.Collections.Generic.List[string]
    $candidates.Add((Join-Path $PSScriptRoot 'PythonRuntime\python.exe'))
    foreach ($root in @('HKCU:\Software\Python\PythonCore','HKLM:\Software\Python\PythonCore','HKLM:\Software\WOW6432Node\Python\PythonCore')) {
        if (!(Test-Path $root)) { continue }
        foreach ($v in @(Get-ChildItem $root -ErrorAction SilentlyContinue)) {
            $install=Join-Path $v.PSPath 'InstallPath'
            if (!(Test-Path $install)) { continue }
            $item=Get-Item $install
            $exe=$item.GetValue('ExecutablePath')
            $dir=$item.GetValue('')
            if ($exe) { $candidates.Add([string]$exe) }
            if ($dir) { $candidates.Add((Join-Path $dir 'python.exe')) }
        }
    }
    foreach ($root in @($env:LOCALAPPDATA,$env:ProgramFiles,${env:ProgramFiles(x86)})) {
        if (!$root) { continue }
        foreach ($v in @('314','313','312','311','310')) {
            $candidates.Add((Join-Path $root "Programs\Python\Python$v\python.exe"))
            $candidates.Add((Join-Path $root "Python$v\python.exe"))
        }
    }
    # Probe explicit candidates before launching installation. Include PATH and py launcher.
    foreach ($path in ($candidates | Select-Object -Unique)) { if (Is-Python $path) { return $path } }
    foreach ($name in @('python.exe','python3.exe')) {
        foreach ($cmd in @(Get-Command $name -All -ErrorAction SilentlyContinue)) {
            if (Is-Python $cmd.Source) { return $cmd.Source }
        }
    }
    return $null
}
function Install-Python {
    Step 'Python not found. Downloading official Python 3.12.10 installer (no Winget)'
    $uri='https://www.python.org/ftp/python/3.12.10/python-3.12.10-amd64.exe'
    $installer=Join-Path $env:TEMP 'NanoThrust_python_3.12.10-amd64.exe'
    [Net.ServicePointManager]::SecurityProtocol=[Net.SecurityProtocolType]::Tls12
    $ProgressPreference='SilentlyContinue'
    if (!(Test-Path $installer) -or (Get-Item $installer).Length -lt 20000000) { Invoke-WebRequest -Uri $uri -OutFile $installer -UseBasicParsing -TimeoutSec 240 }
    $signature=Get-AuthenticodeSignature -FilePath $installer
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Subject -notmatch 'Python Software Foundation') { throw 'Python installer signature could not be verified.' }
    $target=Join-Path $PSScriptRoot 'PythonRuntime'
    $result=Invoke-Native $installer @('/quiet','InstallAllUsers=0','PrependPath=0','Include_pip=1','Include_tcltk=1','Include_launcher=0',"TargetDir=$target",'/log',(Join-Path $PSScriptRoot 'python_install_log.txt'))
    if (Is-Python (Join-Path $target 'python.exe')) { return (Join-Path $target 'python.exe') }
    $found=Find-Python
    if ($found) { return $found }
    # Successful installer exit can mean Python is installed in an alternate directory.
    if ($result.ExitCode -eq 0) {
        Write-Host 'Python setup returned success, but no usable Python interpreter was found.' -ForegroundColor Yellow
    }
    throw "Python installation unsuccessful (exit $($result.ExitCode)); check python_install_log.txt"
}
try {
    if ($Mode -eq 'Run') {
        $exe=Join-Path $PSScriptRoot 'dist\Nano_Thrust_RPM.exe'
        if (Test-Path $exe) { Step 'Opening existing standalone EXE'; Start-Process -FilePath $exe; exit 0 }
    }
    Step 'Finding existing Python (no reinstall when available)'
    $python=Find-Python
    if (!$python) { $python=Install-Python }
    Step "Python found: $python"
    $tk=Invoke-Native $python @('-c','import tkinter') -Quiet
    if ($tk.ExitCode -ne 0) { throw "This Python lacks Tkinter support. Details: $($tk.Output)" }
    $packages=Join-Path $PSScriptRoot '.packages'
    New-Item -Path $packages -ItemType Directory -Force | Out-Null
    # Package directory stays inside project; no virtual environment, admin rights, or PATH edits.
    $env:PYTHONPATH=$packages
    $check='import serial,matplotlib,tkinter; from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg'
    $test=Invoke-Native $python @('-c',$check) -Quiet
    if ($test.ExitCode -ne 0) {
        Step 'Installing missing GUI libraries into project folder'
        $pip=Invoke-Native $python @('-m','pip','--version') -Quiet
        if ($pip.ExitCode -ne 0) {
            Step 'Enabling pip'
            $ep=Invoke-Native $python @('-m','ensurepip','--upgrade')
            if ($ep.ExitCode -ne 0) { throw "pip is unavailable: $($ep.Output)" }
        }
        $install=Invoke-Native $python @('-m','pip','install','--disable-pip-version-check','--prefer-binary','--target',$packages,'-r',(Join-Path $PSScriptRoot 'requirements.txt'))
        if ($install.ExitCode -ne 0) { throw "Package setup failed, exit $($install.ExitCode). See output above." }
    }
    $test=Invoke-Native $python @('-c',$check) -Quiet
    if ($test.ExitCode -ne 0) { throw "GUI libraries failed verification: $($test.Output)" }
    if ($Mode -eq 'BuildExe') {
        Step 'Installing EXE builder if needed'
        $buildCheck=Invoke-Native $python @('-c','import PyInstaller') -Quiet
        if ($buildCheck.ExitCode -ne 0) {
            $install=Invoke-Native $python @('-m','pip','install','--disable-pip-version-check','--prefer-binary','--target',$packages,'pyinstaller>=6,<7')
            if ($install.ExitCode -ne 0) { throw 'Could not install PyInstaller.' }
        }
        Step 'Building standalone Windows executable'
        $build=Invoke-Native $python @('-m','PyInstaller','--noconfirm','--clean','--onefile','--windowed','--name','Nano_Thrust_RPM',(Join-Path $PSScriptRoot 'thrust_rpm_gui.py'))
        if ($build.ExitCode -ne 0) { throw 'EXE build failed. See output above.' }
        Step 'EXE created: dist\Nano_Thrust_RPM.exe'
    } else {
        Step 'Starting Thrust + RPM GUI'
        # GUI stays interactive, starts separately with environment inherited.
        $gui=Join-Path $PSScriptRoot 'thrust_rpm_gui.py'
        Start-Process -FilePath $python -ArgumentList @('"'+$gui+'"') -WorkingDirectory $PSScriptRoot
        Step 'GUI launched'
    }
} catch {
    Write-Host "`nSETUP ERROR: $($_.Exception.Message)" -ForegroundColor Red
    Write-Host "Full error details in: $Log" -ForegroundColor Yellow
    exit 1
} finally { try { Stop-Transcript | Out-Null } catch {} }
