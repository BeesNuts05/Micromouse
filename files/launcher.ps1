# Micromouse launcher - run by Micromouse.bat (and the desktop icon).
#  1. Checks GitHub for a newer version (repo in update_source.txt) and installs it.
#  2. Rebuilds "Micromouse Control Center.exe" if it is missing or the code changed.
#  3. Makes sure the desktop icon exists, then opens the app.
# Your own settings files (settings*.h), sketches, mazes and sensor_test_settings.json are kept.

$ErrorActionPreference = 'Stop'
$F    = Split-Path -Parent $MyInvocation.MyCommand.Path      # ...\MM Python\files
$Root = Split-Path -Parent $F                                 # ...\MM Python
$Exe  = Join-Path $F 'Micromouse Control Center.exe'
$Ico  = Join-Path $F 'app\micromouse.ico'
try { [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12 } catch {}
try { (Get-Item -LiteralPath $F -Force).Attributes = 'Directory, Hidden' } catch {}
foreach ($h in '.gitignore', '.git', '.github', 'README.md', 'docs') { $hp = Join-Path $Root $h; if (Test-Path -LiteralPath $hp) { try { $i = Get-Item -LiteralPath $hp -Force; $i.Attributes = $i.Attributes -bor [IO.FileAttributes]::Hidden } catch {} } }
function Say($t) { Write-Host "  $t" }

# ------------------------------------------------------------------ 1. updates
$updated = $false
$repo = ''; $branch = 'main'
$srcFile = Join-Path $F 'update_source.txt'
if (Test-Path -LiteralPath $srcFile) {
    $line = Get-Content -LiteralPath $srcFile | Where-Object { $_.Trim() -and -not $_.Trim().StartsWith('#') } | Select-Object -First 1
    if ($line) { $p = $line.Trim() -split '\s+'; $repo = $p[0]; if ($p.Count -gt 1) { $branch = $p[1] } }
}
$stampFile = Join-Path $F '.installed_version'
$keepNames = @('sensor_test_settings.json')

if ($repo -and $env:MM_NO_UPDATE -ne '1') {
    try {
        Say "Checking for updates ($repo)..."
        $c = Invoke-RestMethod -Uri "https://api.github.com/repos/$repo/commits/$branch" -Headers @{ 'User-Agent' = 'Micromouse' } -TimeoutSec 6
        $sha = [string]$c.sha
        $have = ''
        if (Test-Path -LiteralPath $stampFile) { $have = (Get-Content -LiteralPath $stampFile -Raw).Trim() }
        if ($sha -and $sha -ne $have) {
            $msg = ([string]$c.commit.message -split "`n")[0]
            Say "Update found: $msg"
            Get-Process -Name 'Micromouse Control Center' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
            $tmp = Join-Path $env:TEMP ('mm_update_' + $sha.Substring(0, 7))
            if (Test-Path -LiteralPath $tmp) { Remove-Item -LiteralPath $tmp -Recurse -Force }
            New-Item -ItemType Directory -Path $tmp | Out-Null
            $zip = Join-Path $tmp 'update.zip'
            Invoke-WebRequest -Uri "https://codeload.github.com/$repo/zip/$sha" -OutFile $zip -UseBasicParsing -TimeoutSec 180
            Expand-Archive -LiteralPath $zip -DestinationPath $tmp -Force
            $top = Get-ChildItem -LiteralPath $tmp -Directory | Select-Object -First 1
            $src = $top.FullName
            if (-not (Test-Path -LiteralPath (Join-Path $src 'files'))) { throw "That repo doesn't look like the MM Python folder (no 'files' folder in it)." }
            $n = 0; $kept = 0
            Get-ChildItem -LiteralPath $src -Recurse -File -Force | ForEach-Object {
                $rel = $_.FullName.Substring($src.Length).TrimStart('\')
                if (-not ($rel -like 'files\*')) { return }                # only the app's files (not the phone site, README, or the running .bat)
                $dst = Join-Path $Root $rel
                $isSetting = ($_.Name -like 'settings*.h') -or ($keepNames -contains $_.Name)
                if ($isSetting -and (Test-Path -LiteralPath $dst)) { $kept++; return }   # keep your own settings
                $d = Split-Path -Parent $dst
                if (-not (Test-Path -LiteralPath $d)) { New-Item -ItemType Directory -Path $d -Force | Out-Null }
                Copy-Item -LiteralPath $_.FullName -Destination $dst -Force
                (Get-Item -LiteralPath $dst -Force).LastWriteTime = Get-Date
                $n++
            }
            Set-Content -LiteralPath $stampFile -Value $sha
            Remove-Item -LiteralPath $tmp -Recurse -Force -ErrorAction SilentlyContinue
            Say "Updated $n file(s); kept your $kept settings file(s)."
            $updated = $true
        } else { Say "Up to date." }
    } catch {
        Say "Couldn't check for updates ($($_.Exception.Message.Split([char]10)[0])) - starting anyway."
    }
}

# ------------------------------------------------------------------ 2. build if needed
$need = $updated -or -not (Test-Path -LiteralPath $Exe)
if (-not $need) {
    $e = (Get-Item -LiteralPath $Exe).LastWriteTime
    $dirs = @('app', 'maze_simulator', 'sensor_test') | ForEach-Object { Join-Path $F $_ } | Where-Object { Test-Path -LiteralPath $_ }
    $need = [bool](Get-ChildItem -LiteralPath $dirs -Recurse -Filter *.py | Where-Object { $_.LastWriteTime -gt $e })
}
if ($need) {
    Write-Host ''
    Say '============================================================'
    Say '  Micromouse - building the app (about 2 minutes)'
    Say '============================================================'
    if (-not (Get-Command python -ErrorAction SilentlyContinue)) {
        Say 'Python not found. Install Python 3.10+ from python.org - tick "Add python.exe to PATH" - then run Micromouse again.'
        Start-Process 'https://www.python.org/downloads/'; exit 1
    }
    Get-Process -Name 'Micromouse Control Center' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
    Say '[1/2] Installing build tools...'
    & python -m pip install --quiet --upgrade pyinstaller bleak pyserial
    if ($LASTEXITCODE -ne 0) { Say 'pip failed - check the internet connection.'; exit 1 }
    Say '[2/2] Building...'
    $work = Join-Path $env:TEMP 'micromouse_build'
    & python -m PyInstaller --noconfirm --clean --onefile --windowed --log-level WARN --name 'Micromouse Control Center' `
        --icon $Ico --add-data "$Ico;." `
        --paths (Join-Path $F 'maze_simulator\mazesim') --paths (Join-Path $F 'maze_simulator\mazesim\firmware_sim') --paths (Join-Path $F 'sensor_test') `
        --hidden-import maze_sim --hidden-import sensor_test --hidden-import build_sim --hidden-import serial `
        --hidden-import serial.tools.list_ports --hidden-import csv --hidden-import asyncio `
        --collect-all bleak --collect-submodules winrt `
        --distpath $F --workpath $work --specpath $work (Join-Path $F 'app\micromouse_app.py')
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $Exe)) { Say 'Build failed - scroll up for the error.'; exit 1 }
    Say 'Built.'
}

# ------------------------------------------------------------------ 3. desktop icon + start
try {
    $desk = [Environment]::GetFolderPath('Desktop')
    $lnk = Join-Path $desk 'Micromouse.lnk'
    $sh = New-Object -ComObject WScript.Shell
    $s = $sh.CreateShortcut($lnk)
    $s.TargetPath = Join-Path $Root 'Micromouse.bat'      # goes through here so it always checks for updates
    $s.WorkingDirectory = $Root
    $s.IconLocation = $Ico
    $s.WindowStyle = 7                                   # minimized console
    $s.Description = 'Micromouse Control Center'
    $s.Save()
} catch { Say "Couldn't make the desktop icon: $($_.Exception.Message)" }

Start-Process -FilePath $Exe -WorkingDirectory $F
exit 0
