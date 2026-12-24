# Pushpak Thrust Stand - install Python for CURRENT USER only.
# Downloads directly from python.org over HTTPS; checks Windows signature.
# Does not change system PATH, does not require admin access normally.
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$PythonVersion = '3.11.9'
$Url = "https://www.python.org/ftp/python/$PythonVersion/python-$PythonVersion-amd64.exe"
$Target = Join-Path $env:LOCALAPPDATA 'PushpakThrustStand\Python311'
$Exe = Join-Path $Target 'python.exe'
$Download = Join-Path $env:TEMP ("pushpak_python_" + $PythonVersion + "_amd64.exe")
try {
    if (-not [Environment]::Is64BitOperatingSystem) { throw 'This package needs 64-bit Windows.' }
    if (Test-Path -LiteralPath $Exe) {
        $checkOut = Join-Path $env:TEMP ('pushpak_pycheck_' + [guid]::NewGuid().ToString('N') + '.txt')
        $checkErr = Join-Path $env:TEMP ('pushpak_pycheck_' + [guid]::NewGuid().ToString('N') + '_err.txt')
        try {
            $verifier = Join-Path $PSScriptRoot 'PUSHPAK_VERIFY_RUNTIME.py'
            $check = Start-Process -FilePath $Exe -ArgumentList ('"'+$verifier+'"') -Wait -PassThru -NoNewWindow -RedirectStandardOutput $checkOut -RedirectStandardError $checkErr
            if ($check.ExitCode -eq 0 -and ((Get-Content -LiteralPath $checkOut -Raw) -match 'PUSHPAK_PYTHON_RUNTIME_OK')) {
                Write-Host '[OK] Local Pushpak Python already installed.'
                exit 0
            }
        } catch { Write-Host ('[INFO] Existing project Python did not start: ' + $_.Exception.Message) }
        finally { Remove-Item -LiteralPath $checkOut,$checkErr -Force -ErrorAction SilentlyContinue }
    }
    Write-Host '[DOWNLOAD] Official Python 3.11.9 (64-bit) from python.org ...'
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    if (-not (Test-Path -LiteralPath $Download) -or (Get-Item -LiteralPath $Download).Length -lt 10000000) {
        Invoke-WebRequest -Uri $Url -OutFile $Download -UseBasicParsing -TimeoutSec 180
    }
    if ((Get-Item -LiteralPath $Download).Length -lt 10000000) { throw 'Python download is incomplete.' }
    $signature = Get-AuthenticodeSignature -FilePath $Download
    if ($signature.Status -ne 'Valid') {
        throw ("Python installer digital signature not valid: " + $signature.Status + '. Aborting.')
    }
    Write-Host '[INSTALL] Installing Python for this Windows user only ...'
    $PythonInstallOptions = @('/quiet', 'InstallAllUsers=0', 'PrependPath=0', 'Include_launcher=0',
              'Include_test=0', 'Include_pip=1', 'Include_tcltk=1',
              ('TargetDir="' + $Target + '"'))
    $process = Start-Process -FilePath $Download -ArgumentList $PythonInstallOptions -Wait -PassThru
    if ($process.ExitCode -notin @(0,3010)) { throw ("Python installation failed, exit code " + $process.ExitCode) }
    if (-not (Test-Path -LiteralPath $Exe)) { throw 'Installer finished but python.exe was not created.' }
    $checkOut = Join-Path $env:TEMP ('pushpak_verify_' + [guid]::NewGuid().ToString('N') + '.txt')
    $checkErr = Join-Path $env:TEMP ('pushpak_verify_' + [guid]::NewGuid().ToString('N') + '_err.txt')
    try {
        $verifier = Join-Path $PSScriptRoot 'PUSHPAK_VERIFY_RUNTIME.py'
        $check = Start-Process -FilePath $Exe -ArgumentList ('"'+$verifier+'"') -Wait -PassThru -NoNewWindow -RedirectStandardOutput $checkOut -RedirectStandardError $checkErr
        if ($check.ExitCode -ne 0 -or -not ((Get-Content -LiteralPath $checkOut -Raw) -match 'PUSHPAK_PYTHON_RUNTIME_OK')) {
            throw ('Installed Python verification failed: ' + (Get-Content -LiteralPath $checkErr -Raw -ErrorAction SilentlyContinue))
        }
    } finally { Remove-Item -LiteralPath $checkOut,$checkErr -Force -ErrorAction SilentlyContinue }
    Write-Host '[OK] Python is ready.'
    exit 0
} catch {
    Write-Host ('[ERROR] ' + $_.Exception.Message) -ForegroundColor Red
    Write-Host 'Check internet, antivirus/policy restrictions, or try installing Python 3.11 64-bit from python.org.'
    exit 1
}
