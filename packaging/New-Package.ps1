[CmdletBinding()]
param(
    [string]$Asi,
    [string]$SdkDir,
    [string]$OutputDir
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem
$project = Split-Path -Parent $PSScriptRoot
if (!$Asi) { $Asi = Join-Path $project 'build/mod/Release/SR2Delirium.asi' }
if (!$SdkDir) { $SdkDir = Join-Path $project 'build/delirium-sdk' }
if (!$OutputDir) { $OutputDir = Join-Path $project 'dist' }
$OutputDir = [IO.Directory]::CreateDirectory($ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDir)).FullName
$dll = Join-Path $SdkDir 'bin/delirium_physics.dll'

function Check-Win32([string]$Path,[string[]]$RequiredNames) {
    $b = [IO.File]::ReadAllBytes((Get-Item -LiteralPath $Path).FullName)
    if ($b.Length -lt 256 -or [BitConverter]::ToUInt16($b,0) -ne 0x5a4d) { throw "$Path is missing a DOS header." }
    $pe = [BitConverter]::ToInt32($b,0x3c)
    if ($pe -lt 0x40 -or $pe -gt $b.Length-26 -or [BitConverter]::ToUInt32($b,$pe) -ne 0x4550 -or
        [BitConverter]::ToUInt16($b,$pe+4) -ne 0x14c -or [BitConverter]::ToUInt16($b,$pe+24) -ne 0x10b -or
        !([BitConverter]::ToUInt16($b,$pe+22) -band 0x2000)) { throw "$Path must be a Win32 x86 DLL." }
    $names=[Text.Encoding]::ASCII.GetString($b)
    foreach ($entry in $RequiredNames) {
        if ($names.IndexOf("$entry`0",[StringComparison]::OrdinalIgnoreCase) -lt 0) { throw "$Path is missing the expected $entry symbol or import name." }
    }
}
function Add-File($Table,[string]$Name,[string]$Path) {
    $file = Get-Item -Force -LiteralPath $Path
    if ($file.PSIsContainer -or $file.Length -eq 0 -or ($file.Attributes -band [IO.FileAttributes]::ReparsePoint)) { throw "Expected a regular, nonempty file at $Path" }
    if ($Table.Contains($Name)) { throw "Duplicate archive entry $Name" }
    $Table.Add($Name,$file.FullName)
}
function New-VerifiedZip($Table,[string]$Path) {
    $tmp = Join-Path $OutputDir ([Guid]::NewGuid().ToString('N') + '.tmp')
    try {
        $zip = [IO.Compression.ZipArchive]::new([IO.File]::Open($tmp,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write), [IO.Compression.ZipArchiveMode]::Create)
        try {
            foreach ($name in $Table.Keys) {
                $null = [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip,$Table[$name],$name,[IO.Compression.CompressionLevel]::Optimal)
            }
        } finally { $zip.Dispose() }
        $zip = [IO.Compression.ZipFile]::OpenRead($tmp)
        try {
            if ($zip.Entries.Count -ne $Table.Count) { throw 'Archive entry count mismatch.' }
            foreach ($entry in $zip.Entries) {
                if (!$Table.Contains($entry.FullName)) { throw "Unexpected archive entry $($entry.FullName)" }
                $stream = $entry.Open()
                try { $digest = (Get-FileHash -InputStream $stream -Algorithm SHA256).Hash } finally { $stream.Dispose() }
                if ($digest -ne (Get-FileHash -LiteralPath $Table[$entry.FullName] -Algorithm SHA256).Hash) { throw "Archive digest mismatch for $($entry.FullName)" }
            }
        } finally { $zip.Dispose() }
        if ([IO.File]::Exists($Path)) { [IO.File]::Replace($tmp,$Path,[NullString]::Value) } else { [IO.File]::Move($tmp,$Path) }
        Write-Output "Verified $($Table.Count) files in $Path"
    } finally { if ([IO.File]::Exists($tmp)) { [IO.File]::Delete($tmp) } }
}

$doorApi = @('nm_agent_task_car_door','nm_agent_car_door_state','nm_agent_car_door_target','nm_agent_car_door_palms','nm_agent_car_door_pins','nm_agent_car_door_release')
$recoveryApi = @('nm_agent_get_part_velocity','nm_agent_get_part_contact','nm_agent_get_com','nm_world_raycast')
$aimApi = @('nm_agent_begin_prop_aim','nm_agent_prop_aim_target','nm_agent_prop_aim_state','nm_agent_prop_aim_up','nm_agent_prop_aim_get_up')
Check-Win32 $Asi (@('InitializeASI','delirium_physics.dll','nm_agent_hold_wound','nm_agent_set_wound_palms','nm_agent_set_wound_target') + $doorApi + $recoveryApi + $aimApi)
Check-Win32 $dll (@('nm_world_step_agents','nm_rig_pose','nm_unlock','nm_agent_get_capsule_transforms','nm_agent_hold_wound','nm_agent_set_wound_palms','nm_agent_set_wound_target','nm_agent_wound_state') + $doorApi + $recoveryApi + $aimApi)
$binary = [ordered]@{}
Add-File $binary 'scripts/SR2Delirium.asi' $Asi
Add-File $binary 'sr2_verify_build.exe' (Join-Path (Split-Path -Parent $Asi) 'sr2_verify_build.exe')
Add-File $binary 'delirium_physics.dll' $dll
Add-File $binary 'Delirium-Notices.zip' (Join-Path $SdkDir 'Delirium-Notices.zip')
Add-File $binary 'prepare-data.ps1' (Join-Path $project 'engine/prepare-data.ps1')
Add-File $binary 'LICENSE' (Join-Path $project 'LICENSE')
foreach ($name in 'LICENSE-Delirium','ThirdParty.md','Manage-Mod.ps1','Install-Juiced.ps1','Install.md') {
    Add-File $binary $name (Join-Path $PSScriptRoot $name)
}
$source = [ordered]@{}
foreach ($name in 'LICENSE','.gitignore','CMakeLists.txt') { Add-File $source $name (Join-Path $project $name) }
if (Test-Path -LiteralPath (Join-Path $project 'README.md')) { Add-File $source 'README.md' (Join-Path $project 'README.md') }
foreach ($area in 'engine','host','mod','pose','packaging') {
    foreach ($file in (Get-ChildItem -LiteralPath (Join-Path $project $area) -File | Sort-Object Name)) {
        if ($file.Extension -in '.cpp','.hpp','.def','.ps1','.md','.cs','.manifest' -or $file.Name -in 'CMakeLists.txt','LICENSE-Delirium','LICENSE-mutants','sr2-sdk.patch') {
            Add-File $source "$area/$($file.Name)" $file.FullName
        }
    }
}
New-VerifiedZip $source (Join-Path $OutputDir 'SR2Delirium-Source.zip')
New-VerifiedZip $binary (Join-Path $OutputDir 'SR2Delirium-Win32.zip')
& (Join-Path $PSScriptRoot 'New-Installer.ps1') -Package (Join-Path $OutputDir 'SR2Delirium-Win32.zip') -Output (Join-Path $OutputDir 'SR2Delirium-Setup.exe')
