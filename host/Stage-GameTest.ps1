[CmdletBinding()]
param(
    [Parameter(Mandatory)][string] $GameDirectory,
    [Parameter(Mandatory)][string] $Destination,
    [Parameter(Mandatory)][string] $LoaderPath,
    [string] $PackageDirectory
)

$ErrorActionPreference = 'Stop'
$game = (Get-Item -LiteralPath $GameDirectory).FullName
$destinationPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Destination)
$gameExe = Join-Path $game 'SR2_pc.exe'
$gameHashes = @(
    '7D119931C7356A534F7A1B903DD6F920E417249D128438E939EDB35B0DC2F244'
    '473FA71D11A9873165D0F56CD88AF448D0D4398120C83AC29547033E80BEE422'
)
$loaderHash = '9223BC8EB76E7A5C896806FBFB0433B1A29A36123C8D3034E76A820CEB858780'

if ($gameHashes -notcontains (Get-FileHash -LiteralPath $gameExe).Hash) {
    throw 'The game directory must contain a supported Saints Row 2 Steam executable.'
}
if ((Get-FileHash -LiteralPath $LoaderPath).Hash -ne $loaderHash) {
    throw 'Supply dinput8.dll from the x86 Ultimate ASI Loader v10.0.5 NoPDB release.'
}
if (Test-Path -LiteralPath $destinationPath) {
    throw 'Choose a new directory for the isolated game copy.'
}

$sources = @($game)
if ($PackageDirectory) {
    $package = (Get-Item -LiteralPath $PackageDirectory).FullName
    if (-not (Test-Path -LiteralPath (Join-Path $package 'scripts\SR2Delirium.asi') -PathType Leaf)) {
        throw 'The package must contain scripts\SR2Delirium.asi.'
    }
    $sources += $package
}
foreach ($source in $sources) {
    if ($destinationPath.StartsWith($source.TrimEnd('\') + '\', [StringComparison]::OrdinalIgnoreCase)) {
        throw 'Choose a test directory outside the source trees.'
    }
}

# Source files are copied. Directory links, file links and junctions could let
# an isolated test write back to an original file, so report them up front.
$copies = foreach ($source in $sources) {
    $root = Get-Item -LiteralPath $source
    if ($root.Attributes -band [IO.FileAttributes]::ReparsePoint) {
        throw "Choose the actual source directory for $source."
    }
    $entries = @(Get-ChildItem -LiteralPath $source -Recurse -Force)
    foreach ($entry in $entries) {
        if ($entry.Attributes -band [IO.FileAttributes]::ReparsePoint) {
            throw "Resolve the linked entry before staging: $($entry.FullName)"
        }
        [PSCustomObject]@{
            Entry = $entry
            Destination = Join-Path $destinationPath $entry.FullName.Substring($source.TrimEnd('\').Length + 1)
        }
    }
}

$null = New-Item -ItemType Directory -Path $destinationPath
foreach ($copy in $copies) {
    if ($copy.Entry.PSIsContainer) {
        $null = [IO.Directory]::CreateDirectory($copy.Destination)
    } else {
        $null = [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($copy.Destination))
        if ([IO.File]::Exists($copy.Destination)) {
            throw "The package conflicts with a file in the copied game: $($copy.Destination)"
        }
        [IO.File]::Copy($copy.Entry.FullName, $copy.Destination)
    }
}
$stagedLoader = Join-Path $destinationPath 'dinput8.dll'
if ([IO.File]::Exists($stagedLoader)) {
    if ((Get-FileHash -LiteralPath $stagedLoader).Hash -ne $loaderHash) {
        throw 'The copied game already has a different dinput8.dll.'
    }
} else {
    [IO.File]::Copy((Get-Item -LiteralPath $LoaderPath).FullName, $stagedLoader)
}
Write-Output "Staged the isolated game files in $destinationPath"
