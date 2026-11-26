[CmdletBinding()]
param(
    [string]$SourceDir,
    [string]$BuildDir,
    [string]$OutputDir,
    [string]$Cargo = 'cargo',
    [switch]$Offline
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$revision = '23aea85bc761c11b6d3798725ef42364e31ffeb4'
$upstream = 'https://github.com/PVCPC/delirium-physics.git'
if (!$SourceDir) { $SourceDir = Join-Path $project '.work/delirium-upstream' }
if (!$BuildDir) { $BuildDir = Join-Path $project '.work/delirium-build' }
if (!$OutputDir) { $OutputDir = Join-Path $project 'build/delirium-sdk' }
$SourceDir = [System.IO.Path]::GetFullPath($SourceDir)
$BuildDir = [System.IO.Path]::GetFullPath($BuildDir)
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)

function Invoke-Git([string[]]$Arguments) {
    & git @Arguments
    if ($LASTEXITCODE -ne 0) { throw 'Git could not prepare the pinned Delirium source.' }
}

if (!(Test-Path -LiteralPath (Join-Path $SourceDir '.git'))) {
    if ($Offline) { throw "The pinned source is missing from $SourceDir." }
    if ((Test-Path -LiteralPath $SourceDir) -and (Get-ChildItem -Force -LiteralPath $SourceDir | Select-Object -First 1)) {
        throw "Select an empty directory or the pinned Git checkout with -SourceDir."
    }
    $null = New-Item -ItemType Directory -Force $SourceDir
    Invoke-Git @('init', $SourceDir)
}
$head = & git -C $SourceDir rev-parse --verify --quiet HEAD
if ($LASTEXITCODE -ne 0) {
    if (Get-ChildItem -Force -LiteralPath $SourceDir | Where-Object Name -ne '.git' | Select-Object -First 1) {
        throw "The uncommitted checkout at $SourceDir contains existing files."
    }
    & git -C $SourceDir cat-file -e "$revision^{commit}" 2>$null
    if ($LASTEXITCODE -ne 0) {
        if ($Offline) { throw "The requested revision is missing from the offline checkout." }
        Invoke-Git @('-C', $SourceDir, 'fetch', '--depth', '1', $upstream, $revision)
    }
    Invoke-Git @('-C', $SourceDir, 'checkout', '--detach', $revision)
    $head = Invoke-Git @('-C', $SourceDir, 'rev-parse', 'HEAD')
}
if ($head -ne $revision) {
    throw "$SourceDir must contain Delirium revision $revision. Use -SourceDir to select a new checkout."
}
if (Invoke-Git @('-C', $SourceDir, 'status', '--porcelain', '--untracked-files=no')) {
    throw "The pinned sources in $SourceDir have local modifications. Select a clean checkout with -SourceDir."
}
# Keep the upstream checkout pristine. The build owns a detached directory
# containing exactly the published SR2 compatibility changes.
$patch = (Get-Item -LiteralPath (Join-Path $PSScriptRoot 'sr2-sdk.patch')).FullName
$patchId = (Get-FileHash -Algorithm SHA256 -LiteralPath $patch).Hash.Substring(0,16)
$patched = Join-Path $BuildDir "sr2-sdk-source-$patchId"
if (!(Test-Path -LiteralPath (Join-Path $patched '.git'))) {
    $null = [IO.Directory]::CreateDirectory($BuildDir)
    Invoke-Git @('-C', $SourceDir, 'worktree', 'add', '--detach', $patched, $revision)
}
if ((Invoke-Git @('-C', $patched, 'rev-parse', 'HEAD')) -ne $revision) {
    throw "The SDK build directory $patched contains a different upstream revision."
}
$actual = (Invoke-Git @('-C', $patched, 'diff', 'HEAD', '--full-index', '--no-ext-diff', '--binary', '--no-color')) -join "`n"
if (!$actual) {
    Invoke-Git @('-C', $patched, 'apply', '--index', $patch)
    $actual = (Invoke-Git @('-C', $patched, 'diff', 'HEAD', '--full-index', '--no-ext-diff', '--binary', '--no-color')) -join "`n"
}
$expected = [IO.File]::ReadAllText($patch).Replace("`r`n","`n").TrimEnd([char]10)
if ($actual -cne $expected) { throw "The SDK sources in $patched differ from the published compatibility patch." }
$SourceDir = $patched
$cargoPath = (Get-Command $Cargo -CommandType Application -ErrorAction Stop).Source
$rustBin = Split-Path -Parent $cargoPath
$previousPath = $env:Path
$previousCargo = $env:CARGO_HOME
$previousFlags = $env:CARGO_ENCODED_RUSTFLAGS
$env:Path = "$rustBin;$previousPath"
if (!$env:CARGO_HOME) { $env:CARGO_HOME = Join-Path $project '.work/delirium-cargo' }
$separator = [char]31
$flags = @()
if ($previousFlags) { $flags += $previousFlags.Split($separator) }
elseif ($env:RUSTFLAGS) { $flags += @(($env:RUSTFLAGS.Trim() -split '\s+') | Where-Object { $_ }) }
# Rust includes file paths in release panic locations. Keep source references
# usable without shipping the builder's Windows username or private paths.
foreach ($pair in @(@($project,'sr2-delirium'),@($SourceDir,'delirium-physics'),@([IO.Path]::GetFullPath($env:CARGO_HOME),'cargo'))) {
    $flags += "--remap-path-prefix=$($pair[0])=$($pair[1])"
}
$env:CARGO_ENCODED_RUSTFLAGS = $flags -join $separator
$options = @('build', '--release', '--locked', '--target', 'i686-pc-windows-msvc',
             '--target-dir', $BuildDir, '--manifest-path', (Join-Path $SourceDir 'Cargo.toml'), '-p', 'delirium-sdk')
if ($Offline) { $options += '--offline' }
try {
    & $cargoPath @options
    if ($LASTEXITCODE -ne 0) { throw 'The i686 Delirium SDK build failed.' }
    $null = New-Item -ItemType Directory -Force $OutputDir
    & (Join-Path $project 'packaging/Write-Notices.ps1') -Cargo $cargoPath -SourceDir $SourceDir -Destination (Join-Path $OutputDir 'Delirium-Notices.zip')
} finally {
    $env:Path = $previousPath
    $env:CARGO_HOME = $previousCargo
    $env:CARGO_ENCODED_RUSTFLAGS = $previousFlags
}

$release = Join-Path $BuildDir 'i686-pc-windows-msvc/release'
foreach ($subdir in @('include', 'lib', 'bin')) {
    $null = New-Item -ItemType Directory -Force (Join-Path $OutputDir $subdir)
}
Copy-Item -LiteralPath (Join-Path $SourceDir 'crates/delirium-sdk/include/delirium_physics.h') -Destination (Join-Path $OutputDir 'include')
Copy-Item -LiteralPath (Join-Path $release 'delirium_physics.dll.lib') -Destination (Join-Path $OutputDir 'lib')
Copy-Item -LiteralPath (Join-Path $release 'delirium_physics.dll') -Destination (Join-Path $OutputDir 'bin')
Copy-Item -LiteralPath (Join-Path $SourceDir 'LICENSE') -Destination (Join-Path $OutputDir 'LICENSE-Delirium')
Write-Output "Delirium SDK $revision (i686-pc-windows-msvc) is in $OutputDir"
