# Pushpak Windows bootstrap, PowerShell 5.1+.
# Importantly, native stderr is never redirected using 2>$null with ErrorAction Stop.
param([ValidateSet('InstallAndRun','SetupOnly','RunGUI','RunDAQ')][string]$Mode='InstallAndRun')
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
# This script lives in Software\setup; the program files are one level up.
$SetupDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root = Split-Path -Parent $SetupDir
$Log = Join-Path $Root 'pushpak_setup.log'
$Py = Join-Path $env:LOCALAPPDATA 'PushpakThrustStand\Python311\python.exe'
$EnvDir = Join-Path $Root '.pushpak_venv'
$VenvPy = Join-Path $EnvDir 'Scripts\python.exe'
$Installer = Join-Path $SetupDir 'INSTALL_PYTHON_AUTOMATICALLY.ps1'
$Core = Join-Path $Root 'requirements_core.txt'
$GUI = Join-Path $Root 'pushpak_motor_test_gui_final_voltagefix.py'
$DAQ = Join-Path $Root 'gsv8_probe.py'
$Probe = Join-Path $SetupDir 'PUSHPAK_VERIFY_RUNTIME.py'
$DepsProbe = Join-Path $SetupDir 'PUSHPAK_VERIFY_GUI_DEPS.py'

function Say([string]$Message) {
    Write-Host $Message
    try { Add-Content -LiteralPath $Log -Value $Message -Encoding UTF8 -ErrorAction SilentlyContinue } catch {}
}
# Start-Process captures BOTH output streams as files. Thus a Python traceback does
# not itself terminate PowerShell on Windows PowerShell 5.1.
function RunCapture([string]$Exe, [string]$CommandLine, [string]$Label, [bool]$VerboseFailure=$true) {
    $out = Join-Path $env:TEMP ('pushpak_' + [guid]::NewGuid().ToString('N') + '_out.txt')
    $err = Join-Path $env:TEMP ('pushpak_' + [guid]::NewGuid().ToString('N') + '_err.txt')
    $stdout = ''; $stderr = ''; $exitCode = 9999
    # `$args` is a PowerShell automatic variable. Never use it for arguments.
    if ([string]::IsNullOrWhiteSpace($CommandLine)) {
        throw ('Missing process arguments for: ' + $Exe + ' [' + $Label + ']')
    }
    try {
        $p = Start-Process -FilePath $Exe -ArgumentList $CommandLine -WorkingDirectory $Root -Wait -PassThru -NoNewWindow -RedirectStandardOutput $out -RedirectStandardError $err -ErrorAction Stop
        $exitCode = $p.ExitCode
        if (Test-Path -LiteralPath $out) { $stdout = [string](Get-Content -LiteralPath $out -Raw -ErrorAction SilentlyContinue) }
        if (Test-Path -LiteralPath $err) { $stderr = [string](Get-Content -LiteralPath $err -Raw -ErrorAction SilentlyContinue) }
    } catch {
        $stderr = 'Could not run ' + $Exe + ': ' + $_.Exception.Message
    } finally {
        Remove-Item -LiteralPath $out,$err -Force -ErrorAction SilentlyContinue
    }
    if ($stdout) { Add-Content -LiteralPath $Log -Value ('['+$Label+' STDOUT]'+[Environment]::NewLine+$stdout) -ErrorAction SilentlyContinue }
    if ($stderr) { Add-Content -LiteralPath $Log -Value ('['+$Label+' STDERR]'+[Environment]::NewLine+$stderr) -ErrorAction SilentlyContinue }
    if (($exitCode -ne 0) -and $VerboseFailure) {
        Say ('[DETAIL] ' + $Label + ' failed (exit code ' + $exitCode + ').')
        if ($stderr) { Say ('[DETAIL] ' + (($stderr.Trim() -split '\r?\n' | Select-Object -Last 12) -join [Environment]::NewLine)) }
        elseif ($stdout) { Say ('[DETAIL] ' + (($stdout.Trim() -split '\r?\n' | Select-Object -Last 12) -join [Environment]::NewLine)) }
    }
    return @{ ExitCode=$exitCode; Out=$stdout; Err=$stderr }
}
function IsPython([string]$Exe) {
    if (-not (Test-Path -LiteralPath $Exe -PathType Leaf)) { return $false }
    $r = RunCapture $Exe ('"'+$Probe+'"') 'PYTHON_VERIFICATION' $false
    return (($r.ExitCode -eq 0) -and ($r.Out -match 'PUSHPAK_PYTHON_RUNTIME_OK'))
}
function DepsOK([string]$Exe) {
    $r = RunCapture $Exe ('"'+$DepsProbe+'"') 'PACKAGE_VERIFICATION' $false
    return (($r.ExitCode -eq 0) -and ($r.Out -match 'PUSHPAK_GUI_DEPS_OK'))
}
try {
    # Replace only the setup log; never delete measurement logs/calibration data.
    Set-Content -LiteralPath $Log -Value ('PUSHPAK SETUP ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss') + ' Mode=' + $Mode) -Encoding UTF8
    Say '========================================================='
    Say ' PUSHPAK THRUST STAND - AUTOMATIC INSTALL / REPAIR'
    Say '========================================================='
    if (-not (Test-Path -LiteralPath $GUI)) { throw 'GUI source not found. Extract the entire ZIP first.' }
    if (-not (Test-Path -LiteralPath $Core)) { throw 'Missing requirements_core.txt. Extract the entire ZIP.' }
    if (-not (Test-Path -LiteralPath $Probe)) { throw 'Missing runtime verification helper. Extract the entire ZIP.' }
    Say '[STEP 1/3] Checking Python 3.11 x64 ...'
    if (-not (IsPython $Py)) {
        Say '[INSTALL] No working project Python found. Downloading/installing official Python 3.11 ...'
        # This is a child process, not a native call with PowerShell stderr redirection.
        $install = RunCapture 'powershell.exe' ('-NoProfile -ExecutionPolicy Bypass -File "'+$Installer+'"') 'PYTHON_INSTALL' $true
        if ($install.Out) { Say $install.Out.Trim() }
        if ($install.ExitCode -ne 0) { throw 'Python auto-install failed; see full error details in pushpak_setup.log.' }
        if (-not (IsPython $Py)) { throw 'Python installer finished but Python cannot start; see pushpak_setup.log.' }
    }
    Say ('[OK] Python ready: ' + $Py)
    Say '[STEP 2/3] Checking local Python environment ...'
    if (-not (IsPython $VenvPy)) {
        if (Test-Path -LiteralPath $EnvDir) {
            Say '[REPAIR] Removing only broken .pushpak_venv (not calibration/log files).'
            Remove-Item -LiteralPath $EnvDir -Recurse -Force
        }
        $create = RunCapture $Py ('-m venv "'+$EnvDir+'"') 'CREATE_VENV' $true
        if ($create.ExitCode -ne 0) { throw 'Could not create the Python environment. Extract to a normal local folder (for example Documents\Pushpak), not OneDrive or Program Files.' }
        if (-not (IsPython $VenvPy)) { throw 'New environment failed its Python runtime check; see log.' }
    }
    Say '[STEP 3/3] Checking GUI requirements ...'
    if (-not (DepsOK $VenvPy)) {
        Say '[INSTALL] Installing GUI libraries (requires internet) ...'
        $PipCommandLine = '-m pip install --disable-pip-version-check --no-input --prefer-binary --timeout 60 --retries 2 -r "'+$Core+'"'
        $pip = RunCapture $VenvPy $PipCommandLine 'PIP_GUI_PACKAGES' $true
        if ($pip.ExitCode -ne 0 -or -not (DepsOK $VenvPy)) { throw 'GUI dependencies could not be installed. See pushpak_setup.log.' }
    }
    Say '[OK] Core GUI libraries are ready.'
    # Optional DAQ library; do not silently claim full GSV functionality if missing.
    $gsv = RunCapture $VenvPy '-c "import gsv86lib"' 'CHECK_GSV_LIBRARY' $false
    if ($gsv.ExitCode -ne 0) {
        Say '[INSTALL] Trying to install optional GSV-8DS Python library ...'
        $gsvInstall = RunCapture $VenvPy '-m pip install --disable-pip-version-check --no-input --prefer-binary --timeout 60 --retries 2 gsv86lib' 'PIP_GSV' $false
        if ($gsvInstall.ExitCode -ne 0) { Say '[WARNING] GSV library unavailable. GUI can run but DAQ may not work. See setup log.' }
    }
    if ($Mode -eq 'SetupOnly') { Say '[OK] Setup complete. Run 01_RUN_PUSHPAK_GUI.bat.'; exit 0 }
    $script = $GUI
    if ($Mode -eq 'RunDAQ') { $script = $DAQ }
    if (-not (Test-Path -LiteralPath $script)) { throw ('Missing application source: ' + $script) }
    Say '[START] Launching Pushpak application...'
    # Launch direct: users see live GUI; errors are captured into setup log if app exits.
    $app = RunCapture $VenvPy ('"'+$script+'"') 'PUSHPAK_APPLICATION' $true
    if ($app.ExitCode -ne 0) { throw ('GUI exited with code ' + $app.ExitCode + '; see pushpak_setup.log.') }
    Say '[OK] Application exited normally.'
    exit 0
} catch {
    Say ('[ERROR] ' + $_.Exception.Message)
    Say ('[LOG FILE] ' + $Log)
    Say 'Send pushpak_setup.log if this error continues.'
    exit 1
}
