<#
.SYNOPSIS
  talOS native Windows 11 developer environment setup (no WSL2 required).

.DESCRIPTION
  Checks and optionally installs the native Windows 11 prerequisites for
  building, simulating, and deploying talOS / FRC robot repositories:
    - Windows Developer Mode (unprivileged symlinks for Bazel & rules_python)
    - Win32 Long Paths enabled (Bazel output paths > 260 chars)
    - Git for Windows (and BAZEL_SH pointing to Git Bash)
    - Python 3.11 (for robot.cmd / rules_python bootstrap)
    - Bazelisk (installed as bazel.exe; honors .bazelversion)
    - Visual Studio 2022 Build Tools with C++ MSVC + LLVM clang-cl + Win11 SDK
      (and BAZEL_LLVM pointing to the clang-cl root)
    - Optional: Node 22 + pnpm 9.15.9 (for rebuilding Studio / Theia web UIs)

.PARAMETER Check
  Report every component status without modifying the system; exit 1 if any
  required component is missing or misconfigured.

.PARAMETER Yes
  Install missing components non-interactively via winget without prompting.

.PARAMETER NoStudio
  Skip Node 22 and pnpm checks/installation.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File talos\tools\setup.ps1 -Check
  powershell -ExecutionPolicy Bypass -File talos\tools\setup.ps1 -Yes
#>

[CmdletBinding()]
param(
    [switch]$Check,
    [switch]$Yes,
    [switch]$NoStudio
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$BAZELISK_VERSION = "v1.30.0"
$PNPM_VERSION = "9.15.9"
$NODE_MAJOR = 22

$Results = New-Object System.Collections.Generic.List[object]
$Hints = New-Object System.Collections.Generic.List[string]
$NeedsReboot = $false

function Add-Result {
    param([string]$Name, [string]$Status, [string]$Detail)
    $Results.Add([PSCustomObject]@{
        Component = $Name
        Status    = $Status
        Detail    = $Detail
    })
}

function Add-Hint {
    param([string]$Text)
    if (-not $Hints.Contains($Text)) {
        $Hints.Add($Text)
    }
}

function Test-IsAdmin {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = New-Object Security.Principal.WindowsPrincipal($identity)
    return $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}

function Get-HostArch {
    $arch = $env:PROCESSOR_ARCHITECTURE
    if ($arch -eq "ARM64") { return "arm64" }
    return "amd64"
}

function Confirm-Action {
    param([string]$Prompt)
    if ($Yes) { return $true }
    $ans = Read-Host "setup: $Prompt [y/N]"
    return ($ans -match '^(y|yes)$')
}

function Have-Cmd {
    param([string]$Name)
    return [bool](Get-Command $Name -ErrorAction SilentlyContinue)
}

function Install-WingetPackage {
    param([string]$Id, [string]$Override = "")
    if (-not (Have-Cmd "winget")) {
        Write-Warning "winget not found; install $Id manually."
        return $false
    }
    $args = @("install", "--id", $Id, "-e", "--source", "winget",
              "--accept-package-agreements", "--accept-source-agreements")
    if ($Yes) { $args += "--silent" }
    if ($Override) { $args += @("--override", $Override) }
    Write-Host "+ winget $($args -join ' ')"
    & winget @args
    return ($LASTEXITCODE -eq 0)
}

function Set-UserEnvVar {
    param([string]$Name, [string]$Value)
    [Environment]::SetEnvironmentVariable($Name, $Value, "User")
    Set-Item -Path "Env:$Name" -Value $Value
}

function Add-ToUserPath {
    param([string]$Dir)
    $current = [Environment]::GetEnvironmentVariable("Path", "User")
    if (-not $current) { $current = "" }
    $parts = $current -split ";" | Where-Object { $_ -ne "" }
    if ($parts -notcontains $Dir) {
        $newPath = ($parts + $Dir) -join ";"
        [Environment]::SetEnvironmentVariable("Path", $newPath, "User")
    }
    if (($env:Path -split ";") -notcontains $Dir) {
        $env:Path = "$Dir;$env:Path"
    }
}

# --- 1. Windows Developer Mode (unprivileged symlinks) -----------------------
function Check-DeveloperMode {
    $regPath = "HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\AppModelUnlock"
    try {
        $val = (Get-ItemProperty -Path $regPath -Name AllowDevelopmentWithoutDevLicense -ErrorAction Stop).AllowDevelopmentWithoutDevLicense
        if ($val -eq 1) {
            return @{ Status = "ok"; Detail = "AllowDevelopmentWithoutDevLicense=1" }
        }
    } catch {}
    return @{ Status = "missing"; Detail = "Developer Mode disabled (required for Bazel/rules_python symlinks)" }
}

function Install-DeveloperMode {
    if (-not (Test-IsAdmin)) {
        Add-Hint "Enable Developer Mode: Settings -> System -> For developers -> Developer Mode (or re-run setup.ps1 as Administrator), then reboot."
        return $false
    }
    $regPath = "HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\AppModelUnlock"
    if (-not (Test-Path $regPath)) { New-Item -Path $regPath -Force | Out-Null }
    Set-ItemProperty -Path $regPath -Name AllowDevelopmentWithoutDevLicense -Type DWord -Value 1
    $script:NeedsReboot = $true
    Add-Hint "Developer Mode was newly enabled; reboot Windows once before running Bazel so symlink privileges take effect."
    return $true
}

# --- 2. Win32 Long Paths -----------------------------------------------------
function Check-LongPaths {
    $regPath = "HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem"
    try {
        $val = (Get-ItemProperty -Path $regPath -Name LongPathsEnabled -ErrorAction Stop).LongPathsEnabled
        if ($val -eq 1) {
            return @{ Status = "ok"; Detail = "LongPathsEnabled=1" }
        }
    } catch {}
    return @{ Status = "missing"; Detail = "LongPathsEnabled is not 1" }
}

function Install-LongPaths {
    if (-not (Test-IsAdmin)) {
        Add-Hint "Enable Win32 Long Paths (as Admin): reg add HKLM\SYSTEM\CurrentControlSet\Control\FileSystem /v LongPathsEnabled /t REG_DWORD /d 1 /f"
        return $false
    }
    $regPath = "HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem"
    Set-ItemProperty -Path $regPath -Name LongPathsEnabled -Type DWord -Value 1
    return $true
}

# --- 3. Git for Windows + BAZEL_SH ------------------------------------------
function Find-GitBash {
    $candidates = @(
        $env:BAZEL_SH,
        "C:\Program Files\Git\usr\bin\bash.exe",
        "C:\Program Files\Git\bin\bash.exe",
        "C:\Program Files (x86)\Git\usr\bin\bash.exe"
    ) | Where-Object { $_ -and (Test-Path $_) }
    return ($candidates | Select-Object -First 1)
}

function Check-Git {
    if (-not (Have-Cmd "git")) {
        return @{ Status = "missing"; Detail = "git not on PATH" }
    }
    $ver = (& git --version) -replace '^git version ', ''
    $bash = Find-GitBash
    if (-not $bash) {
        return @{ Status = "missing"; Detail = "git $ver found, but Git Bash (bash.exe) not found" }
    }
    if (-not $env:BAZEL_SH -or -not (Test-Path $env:BAZEL_SH)) {
        if (-not $Check) {
            Set-UserEnvVar "BAZEL_SH" $bash
        } else {
            Add-Hint "Set BAZEL_SH=$bash (e.g. [Environment]::SetEnvironmentVariable('BAZEL_SH','$bash','User'))"
            return @{ Status = "warn"; Detail = "git $ver; BAZEL_SH unset (found $bash)" }
        }
    }
    return @{ Status = "ok"; Detail = "git $ver (BAZEL_SH=$bash)" }
}

function Install-Git {
    if (-not (Install-WingetPackage "Git.Git")) { return $false }
    $bash = Find-GitBash
    if ($bash) { Set-UserEnvVar "BAZEL_SH" $bash }
    Add-ToUserPath "C:\Program Files\Git\cmd"
    return $true
}

# --- 4. Python 3.11 ----------------------------------------------------------
function Check-Python {
    foreach ($cmd in @("python", "python3")) {
        if (Have-Cmd $cmd) {
            $ver = & $cmd -c "import sys; print('%d.%d.%d' % sys.version_info[:3])" 2>$null
            if ($ver -and ($ver -match '^3\.(9|10|11|12|13)\.')) {
                return @{ Status = "ok"; Detail = "$cmd $ver" }
            }
        }
    }
    return @{ Status = "missing"; Detail = "Python 3.11 not on PATH" }
}

function Install-Python {
    return (Install-WingetPackage "Python.Python.3.11")
}

# --- 5. Bazelisk (bazel.exe) -------------------------------------------------
function Check-Bazel {
    if (Have-Cmd "bazel") {
        $p = (Get-Command "bazel").Source
        return @{ Status = "ok"; Detail = $p }
    }
    if (Have-Cmd "bazelisk") {
        $p = (Get-Command "bazelisk").Source
        Add-Hint "bazelisk is at $p; ensure 'bazel.exe' is on PATH (or copy bazelisk.exe to bazel.exe)."
        return @{ Status = "warn"; Detail = "bazelisk at $p (no 'bazel' shim)" }
    }
    return @{ Status = "missing"; Detail = "bazel / bazelisk not on PATH" }
}

function Install-Bazel {
    $arch = Get-HostArch
    $toolsDir = "C:\tools"
    if (-not (Test-Path $toolsDir)) {
        New-Item -ItemType Directory -Path $toolsDir -Force | Out-Null
    }
    $dest = Join-Path $toolsDir "bazel.exe"
    $url = "https://github.com/bazelbuild/bazelisk/releases/download/$BAZELISK_VERSION/bazelisk-windows-$arch.exe"
    Write-Host "+ Invoke-WebRequest $url -> $dest"
    Invoke-WebRequest -Uri $url -OutFile $dest -UseBasicParsing
    Add-ToUserPath $toolsDir
    return (Test-Path $dest)
}

# --- 5b. Short Bazel output_user_root (avoids Win32 LoadLibrary MAX_PATH) ---
function Check-BazelRoot {
    $rcPath = Join-Path $env:USERPROFILE ".bazelrc"
    if (Test-Path $rcPath) {
        $content = Get-Content -Path $rcPath -Raw -ErrorAction SilentlyContinue
        if ($content -match '(?m)^\s*startup\s+--output_user_root=') {
            return @{ Status = "ok"; Detail = "configured in $rcPath" }
        }
    }
    return @{ Status = "missing"; Detail = "no short --output_user_root in $rcPath (required for rules_python DLL paths < 260 chars)" }
}

function Install-BazelRoot {
    $rcPath = Join-Path $env:USERPROFILE ".bazelrc"
    $line = "startup --output_user_root=C:/_b"
    if (Test-Path $rcPath) {
        Add-Content -Path $rcPath -Value "`r`n# Keep Bazel execroot/runfiles paths under Win32 LoadLibrary 260-char MAX_PATH`r`n$line"
    } else {
        Set-Content -Path $rcPath -Value "# Keep Bazel execroot/runfiles paths under Win32 LoadLibrary 260-char MAX_PATH`r`n$line"
    }
    return $true
}

# --- 6. VS 2022 Build Tools + LLVM clang-cl + BAZEL_LLVM ---------------------
function Find-LlvmRoot {
    $arch = Get-HostArch
    $sub = if ($arch -eq "arm64") { "ARM64" } else { "x64" }
    $candidates = @(
        $env:BAZEL_LLVM,
        "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Tools\Llvm\$sub",
        "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Tools\Llvm\$sub",
        "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Tools\Llvm\$sub",
        "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Tools\Llvm\$sub",
        "C:\Program Files\LLVM"
    ) | Where-Object { $_ -and (Test-Path (Join-Path $_ "bin\clang-cl.exe")) }
    return ($candidates | Select-Object -First 1)
}

function Find-VsWhere {
    $p = "C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe"
    if (Test-Path $p) { return $p }
    return $null
}

function Check-ClangCl {
    $vswhere = Find-VsWhere
    $vsPath = $null
    if ($vswhere) {
        $vsPath = & $vswhere -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2>$null | Select-Object -First 1
        if (-not $vsPath) {
            $vsPath = & $vswhere -products * -requires Microsoft.VisualStudio.Component.VC.Tools.ARM64 -property installationPath 2>$null | Select-Object -First 1
        }
    }
    $llvm = Find-LlvmRoot
    if (-not $vsPath -or -not $llvm) {
        $why = @()
        if (-not $vsPath) { $why += "VS 2022 Build Tools (C++ MSVC + Win11 SDK)" }
        if (-not $llvm) { $why += "LLVM clang-cl + lld-link" }
        return @{ Status = "missing"; Detail = "missing: $($why -join ', ')" }
    }
    foreach ($tool in @("clang-cl.exe", "lld-link.exe", "llvm-lib.exe")) {
        if (-not (Test-Path (Join-Path $llvm "bin\$tool"))) {
            return @{ Status = "missing"; Detail = "$tool not found under $llvm\bin" }
        }
    }
    if (-not $env:BAZEL_LLVM -or -not (Test-Path (Join-Path $env:BAZEL_LLVM "bin\clang-cl.exe"))) {
        if (-not $Check) {
            Set-UserEnvVar "BAZEL_LLVM" $llvm
        } else {
            Add-Hint "Set BAZEL_LLVM=$llvm (so Bazel finds VS Build Tools' clang-cl)"
            return @{ Status = "warn"; Detail = "clang-cl at $llvm, but BAZEL_LLVM is unset" }
        }
    }
    return @{ Status = "ok"; Detail = "VS Build Tools + clang-cl (BAZEL_LLVM=$llvm)" }
}

function Install-ClangCl {
    $arch = Get-HostArch
    $vcComp = if ($arch -eq "arm64") {
        "--add Microsoft.VisualStudio.Component.VC.Tools.ARM64 --add Microsoft.VisualStudio.Component.VC.Llvm.Clang --add Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset"
    } else {
        "--add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.VC.Llvm.Clang --add Microsoft.VisualStudio.Component.VC.Llvm.ClangToolset"
    }
    $override = "--quiet --wait --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended $vcComp"
    $ok = Install-WingetPackage "Microsoft.VisualStudio.2022.BuildTools" $override
    if (-not $ok) {
        Add-Hint "Install Visual Studio 2022 Build Tools with 'Desktop development with C++' and 'C++ Clang Compiler for Windows', then re-run setup.ps1."
        return $false
    }
    $llvm = Find-LlvmRoot
    if ($llvm) { Set-UserEnvVar "BAZEL_LLVM" $llvm }
    return [bool]$llvm
}

# --- 7. Optional: Node 22 + pnpm (Studio / Theia web UI) ---------------------
function Check-NodePnpm {
    if ($NoStudio) {
        return @{ Status = "skipped"; Detail = "-NoStudio" }
    }
    if (-not (Have-Cmd "node")) {
        return @{ Status = "missing"; Detail = "node >= $NODE_MAJOR not found" }
    }
    $nver = (& node --version) -replace '^v', ''
    $nmaj = [int]($nver -split '\.')[0]
    if ($nmaj -lt $NODE_MAJOR) {
        return @{ Status = "wrong-version"; Detail = "node v$nver (need >= $NODE_MAJOR)" }
    }
    if (-not (Have-Cmd "pnpm")) {
        return @{ Status = "missing"; Detail = "node v$nver found, pnpm $PNPM_VERSION missing" }
    }
    $pver = (& pnpm --version 2>$null)
    return @{ Status = "ok"; Detail = "node v$nver, pnpm $pver" }
}

function Install-NodePnpm {
    if (-not (Have-Cmd "node")) {
        if (-not (Install-WingetPackage "OpenJS.NodeJS.LTS")) { return $false }
    }
    if (Have-Cmd "corepack") {
        & corepack enable
        $env:COREPACK_ENABLE_DOWNLOAD_PROMPT = "0"
        & corepack prepare "pnpm@$PNPM_VERSION" --activate
        return ($LASTEXITCODE -eq 0)
    }
    return $false
}

# --- Driver ------------------------------------------------------------------
function Invoke-Component {
    param([string]$Name, [scriptblock]$CheckFn, [scriptblock]$InstallFn)
    $res = & $CheckFn
    if ($res.Status -in @("ok", "warn", "skipped")) {
        Add-Result $Name $res.Status $res.Detail
        return
    }
    if ($Check) {
        Add-Result $Name $res.Status $res.Detail
        return
    }
    Write-Host "setup: --- ${Name}: $($res.Detail) ---"
    if (-not (Confirm-Action "Install/configure $Name?")) {
        Add-Result $Name $res.Status "skipped by user"
        return
    }
    if (-not (& $InstallFn)) {
        Add-Result $Name "failed" $res.Detail
        return
    }
    $after = & $CheckFn
    if ($after.Status -eq "ok") {
        Add-Result $Name "installed" $after.Detail
    } else {
        Add-Result $Name $after.Status $after.Detail
    }
}

Write-Host "setup: Windows 11 ($(Get-HostArch))$(if ($Check) { ', check only' } else { '' })"

Invoke-Component "Developer Mode"  ${function:Check-DeveloperMode} ${function:Install-DeveloperMode}
Invoke-Component "Long Paths"      ${function:Check-LongPaths}     ${function:Install-LongPaths}
Invoke-Component "Git + BAZEL_SH"  ${function:Check-Git}           ${function:Install-Git}
Invoke-Component "Python 3.11"     ${function:Check-Python}        ${function:Install-Python}
Invoke-Component "Bazelisk"        ${function:Check-Bazel}         ${function:Install-Bazel}
Invoke-Component "Bazel Root"      ${function:Check-BazelRoot}     ${function:Install-BazelRoot}
Invoke-Component "VS + clang-cl"   ${function:Check-ClangCl}       ${function:Install-ClangCl}
Invoke-Component "Node + pnpm"     ${function:Check-NodePnpm}      ${function:Install-NodePnpm}

Write-Host ""
$Results | Format-Table -AutoSize

if ($Hints.Count -gt 0) {
    Write-Host "Notes:"
    foreach ($h in $Hints) {
        Write-Host "  - $h"
    }
    Write-Host ""
}

$Bad = @($Results | Where-Object { $_.Status -in @("missing", "wrong-version", "failed") }).Count
if ($Bad -gt 0) {
    if ($Check) {
        Write-Host "$Bad component(s) need attention; run without -Check to install them."
    } else {
        Write-Host "$Bad component(s) failed; see notes above."
    }
    exit 1
}

Write-Host "Ready! Open a new terminal (or reboot if Developer Mode was just enabled), then from your robot repo:"
Write-Host "  .\robot.cmd deploy --dry-run    # verify SystemCore deploy plan"
Write-Host "  .\robot.cmd deploy              # cross-compile & deploy to SystemCore"
Write-Host "  .\robot.cmd sim                 # run native Windows simulation + Studio"
Write-Host "  bazel test --config=fast //...  # run fast unit test suite"
exit 0
