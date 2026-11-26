[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$GtaIV,
    [string]$OutputDir = (Join-Path $env:LOCALAPPDATA 'SR2Delirium/data'),
    [string]$Exporter,
    [string]$ToolDir = (Join-Path $env:LOCALAPPDATA 'SR2Delirium/tools/v0.9.3')
)

$ErrorActionPreference = 'Stop'
$game = Get-Item -LiteralPath $GtaIV
if (!$game.PSIsContainer) { $game = $game.Directory }
$program = Get-Item -LiteralPath (Join-Path $game.FullName 'GTAIV.exe')
$version = $program.VersionInfo
$build = '{0}.{1}.{2}.{3}' -f $version.FileMajorPart,$version.FileMinorPart,$version.FileBuildPart,$version.FilePrivatePart
if ($build -notin '1.2.0.59','1.0.8.0') { throw "This exporter supports GTA IV PC 1.2.0.59 and 1.0.8.0. Found $build." }
if (!(Test-Path -LiteralPath (Join-Path $game.FullName 'pc') -PathType Container)) {
    throw "The GTA IV PC game directory is missing from $($game.FullName)."
}
$ToolDir = [System.IO.Path]::GetFullPath($ToolDir)
$OutputDir = [System.IO.Path]::GetFullPath($OutputDir)
$null = New-Item -ItemType Directory -Force $ToolDir, $OutputDir
if (!$Exporter) {
    $asset = 'delirium-room-0.9.3-windows.zip'
    $digest = '59d5904619e8bb1994c36bb853fa0742d3a3e21f895e9157363103a5a29e9ffd'
    $archive = Join-Path $ToolDir $asset
    if (!(Test-Path -LiteralPath $archive) -or (Get-FileHash -Algorithm SHA256 -LiteralPath $archive).Hash -ne $digest) {
        Invoke-WebRequest -UseBasicParsing -Uri "https://github.com/PVCPC/delirium-physics/releases/download/v0.9.3/$asset" -OutFile $archive
        if ((Get-FileHash -Algorithm SHA256 -LiteralPath $archive).Hash -ne $digest) {
            throw 'The v0.9.3 exporter archive failed its SHA-256 check.'
        }
    }
    $room = Join-Path $ToolDir 'room'
    Expand-Archive -LiteralPath $archive -DestinationPath $room -Force
    $Exporter = Join-Path $room 'delirium-room.exe'
}
$Exporter = (Get-Item -LiteralPath $Exporter).FullName
$stage = New-Item -ItemType Directory -Path (Join-Path $OutputDir ([Guid]::NewGuid().ToString('N')))
$previousProfile = $env:APPDATA
$env:APPDATA = (New-Item -Force -ItemType Directory -Path (Join-Path $ToolDir 'exporter-profile')).FullName
Push-Location (Split-Path -Parent $Exporter)
try {
    & $Exporter --game $game.FullName --export $stage.FullName
    if ($LASTEXITCODE -ne 0) { throw "Delirium's exporter exited with code $LASTEXITCODE." }
} finally {
    Pop-Location
    $env:APPDATA = $previousProfile
}
$outputs = 'build.txt','character.xrt','taskparams.txt'
foreach ($file in $outputs) {
    if ((Get-Item -LiteralPath (Join-Path $stage.FullName $file)).Length -le 0) { throw "The export is missing $file." }
}
foreach ($file in $outputs) {
    Move-Item -LiteralPath (Join-Path $stage.FullName $file) -Destination (Join-Path $OutputDir $file) -Force
}
# Delete the created, now-empty directory. Any unexpected files are preserved.
[System.IO.Directory]::Delete($stage.FullName, $false)
Write-Output "Private data for this installation is in $OutputDir"
