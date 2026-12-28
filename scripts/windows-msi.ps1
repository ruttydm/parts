<#
.SYNOPSIS
    Clean-room Windows MSI installer builder for `parts` using WiX Toolset v4.

.DESCRIPTION
    Compiles `parts.exe` (unless -SkipBuild is passed) and builds a per-machine
    x64 Windows Installer (.msi) from packaging\parts.wxs that installs
    `parts.exe` to Program Files, appends its bin directory to system PATH,
    and registers the `.parts` file association.

.EXAMPLE
    pwsh -File scripts\windows-msi.ps1
    pwsh -File scripts\windows-msi.ps1 -Version 1.0.0 -OutDir dist
#>
[CmdletBinding()]
param(
    [string]$Version = "",
    [string]$BinaryPath = "",
    [string]$OutDir = "dist",
    [switch]$SkipBuild
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

function Get-WorkspaceVersion {
    param([string]$CargoTomlPath)
    $content = Get-Content -Path $CargoTomlPath -Raw
    if ($content -match '(?m)^version\s*=\s*"([^"]+)"') {
        return $Matches[1]
    }
    return "0.1.0"
}

function ConvertTo-MsiVersion {
    param([string]$SemVer)
    $clean = $SemVer.TrimStart('v', 'V')
    $core = ($clean -split '[-+]')[0]
    $parts = @($core -split '\.')
    while ($parts.Count -lt 3) { $parts += "0" }
    $major = [int]$parts[0]
    $minor = [int]$parts[1]
    $patch = [int]$parts[2]
    $rev = if ($parts.Count -ge 4) { [int]$parts[3] } else { 0 }
    return "$major.$minor.$patch.$rev"
}

if ([string]::IsNullOrWhiteSpace($Version)) {
    $Version = Get-WorkspaceVersion -CargoTomlPath (Join-Path $RepoRoot "Cargo.toml")
}

$TagVersion = $Version.TrimStart('v', 'V')
$MsiVersion = ConvertTo-MsiVersion -SemVer $TagVersion

if (-not $SkipBuild) {
    if (-not (Get-Command cargo -ErrorAction SilentlyContinue)) {
        throw "cargo not found on PATH. Install Rust via https://rustup.rs first."
    }
    Write-Host "Building parts.exe (release, locked)..."
    Push-Location $RepoRoot
    try {
        & cargo build --release --locked --bin parts
        if ($LASTEXITCODE -ne 0) {
            throw "cargo build failed with exit code $LASTEXITCODE"
        }
    } finally {
        Pop-Location
    }
}

if ([string]::IsNullOrWhiteSpace($BinaryPath)) {
    $candidates = @(
        (Join-Path $RepoRoot "target\release\parts.exe"),
        (Join-Path $RepoRoot "target\x86_64-pc-windows-msvc\release\parts.exe")
    )
    foreach ($candidate in $candidates) {
        if (Test-Path $candidate) {
            $BinaryPath = $candidate
            break
        }
    }
}

if ([string]::IsNullOrWhiteSpace($BinaryPath) -or -not (Test-Path $BinaryPath)) {
    throw "parts.exe not found. Run without -SkipBuild or pass -BinaryPath."
}
$ResolvedBinary = (Resolve-Path $BinaryPath).Path

if (-not (Get-Command wix -ErrorAction SilentlyContinue)) {
    throw "WiX v4 CLI ('wix') not found on PATH. Install with: dotnet tool install --global wix"
}

$WxsPath = Join-Path $RepoRoot "packaging\parts.wxs"
if (-not (Test-Path $WxsPath)) {
    throw "WiX manifest not found at $WxsPath"
}

$OutFullDir = if ([System.IO.Path]::IsPathRooted($OutDir)) {
    $OutDir
} else {
    Join-Path $RepoRoot $OutDir
}
New-Item -ItemType Directory -Force -Path $OutFullDir | Out-Null

$MsiName = "parts-v$TagVersion-x86_64-windows.msi"
$MsiPath = Join-Path $OutFullDir $MsiName

Write-Host "Packaging $MsiName (MSI version $MsiVersion)..."
& wix build $WxsPath `
    -arch x64 `
    -d "ProductVersion=$MsiVersion" `
    -d "BinaryPath=$ResolvedBinary" `
    -d "RepoRoot=$RepoRoot" `
    -o $MsiPath

if ($LASTEXITCODE -ne 0) {
    throw "wix build failed with exit code $LASTEXITCODE"
}

$Hash = (Get-FileHash -Path $MsiPath -Algorithm SHA256).Hash.ToLowerInvariant()
$ShaPath = "$MsiPath.sha256"
"$Hash  $MsiName" | Set-Content -Path $ShaPath -Encoding ascii

Write-Host "Built Windows MSI: $MsiPath"
Write-Host "SHA-256: $Hash"
