[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$GameDir,
    [Parameter(Mandatory)][string]$Stage,
    [string]$Archive
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$url = 'https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch/releases/download/v9.3.2/SR2_JUICED.zip'
$archiveHash = 'D5B3436122CF7FD602BE7719DDC79BDCD24655A0E4F0E2AD630B196B31D1BC7F'
$stockEngine = '893CA878977A3E03A6F22EF5EE5D36B283A65485B712672D5D9AC439DA3A7F14'
$game = (Get-Item -LiteralPath $GameDir).FullName.TrimEnd('\')
$staging = Get-Item -LiteralPath $Stage
if ($staging.Parent.FullName -ne $game -or $staging.Name -notmatch '^SR2Delirium-stage-[0-9a-f]{32}$' -or
    ($staging.Attributes -band [IO.FileAttributes]::ReparsePoint)) { throw 'Invalid installer staging directory.' }
$temp = Join-Path $staging.FullName 'juiced'
$backupName = 'SR2Delirium-Backups/Juiced/DFEngine.dll'
$original = Join-Path $game 'DFEngine.dll'
$settings = @('juiced.ini','loose.txt','gamecontrollerdb.txt')
$docs = @('license.txt','license-exception.txt','readme.txt','third_party_notices.txt')

function Game-Path([string]$Relative) {
    $parts = $Relative.Replace('\','/').Split('/')
    $path = $game
    foreach ($part in $parts) {
        if (!$part -or $part -eq '.' -or $part -eq '..' -or $part.IndexOfAny([IO.Path]::GetInvalidFileNameChars()) -ge 0) {
            throw "Invalid Juiced archive path: $Relative"
        }
        $path = Join-Path $path $part
        $item = Get-Item -LiteralPath $path -Force -ErrorAction SilentlyContinue
        if ($item -and ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)) { throw "Linked Juiced destination: $path" }
    }
    return $path
}

# The caller serializes installs for this game. Stage on the same volume so the
# DFEngine replacement is atomic and occurs only after every dependency exists.
if (Test-Path -LiteralPath $temp) { throw 'Juiced staging directory already exists.' }
$null = [IO.Directory]::CreateDirectory($temp)
$copy = [Collections.Generic.List[object]]::new()
$directories = [Collections.Generic.List[string]]::new()
$created = [Collections.Generic.List[string]]::new()
$added = [Collections.Generic.List[string]]::new()
$replace = $null
$stream = $null
$zip = $null
try {
    if (!$Archive) {
        Write-Output 'Downloading the official Juiced Patch 9.3.2 (39 MiB)...'
        [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
        $Archive = Join-Path $temp 'SR2_JUICED.zip'
        Invoke-WebRequest -UseBasicParsing -Uri $url -OutFile $Archive
    }
    Add-Type -AssemblyName System.IO.Compression
    $stream = [IO.File]::OpenRead((Get-Item -LiteralPath $Archive).FullName)
    if ((Get-FileHash -InputStream $stream -Algorithm SHA256).Hash -ne $archiveHash) {
        throw 'The Juiced download failed its SHA-256 check. Run setup again to download the official release.'
    }
    $stream.Position = 0
    $zip = [IO.Compression.ZipArchive]::new($stream,[IO.Compression.ZipArchiveMode]::Read,$true)
    Write-Output 'Checking Juiced files and existing mods...'
    $index = 0
    foreach ($entry in $zip.Entries) {
        $relative = $entry.FullName.TrimEnd('/')
        if ($relative -in $docs) { $relative = 'Juiced/Documentation/' + $relative }
        $target = Game-Path $relative
        if (!$entry.Name) {
            if ([IO.File]::Exists($target)) { throw "Juiced needs a directory at $relative." }
            $directories.Add($target)
            continue
        }
        if ([IO.Directory]::Exists($target)) { throw "Juiced needs a file at $relative." }
        $pending = Join-Path $temp ([string]$index++)
        $source = $entry.Open()
        try {
            $out = [IO.File]::Open($pending,[IO.FileMode]::CreateNew)
            try { $source.CopyTo($out) } finally { $out.Dispose() }
        } finally { $source.Dispose() }
        $file = [pscustomobject]@{Source=$pending; Target=$target}
        if ([IO.File]::Exists($target)) {
            $current = (Get-FileHash -LiteralPath $target).Hash
            if ($current -eq (Get-FileHash -LiteralPath $pending).Hash) { continue }
            if ($relative -in $settings -or $relative.EndsWith('.ini',[StringComparison]::OrdinalIgnoreCase)) { continue }
            if ($relative -eq 'DFEngine.dll' -and $current -eq $stockEngine) { $replace = $file; continue }
            throw "Existing $relative differs from Juiced 9.3.2. Your file was preserved. If Juiced is already installed, choose Use installed Juiced or Update / repair. Otherwise move the conflicting file to a backup and retry."
        }
        if ($relative -eq 'DFEngine.dll') { $replace = $file } else { $copy.Add($file) }
    }
    $backup = Game-Path $backupName
    if ($replace -and [IO.File]::Exists($original)) {
        if ([IO.File]::Exists($backup)) {
            if ((Get-FileHash -LiteralPath $backup).Hash -ne $stockEngine) { throw 'The existing DFEngine backup differs from the original. Your game was preserved.' }
        } else {
            $backupCopy = Join-Path $temp 'original.dll'
            [IO.File]::Copy($original,$backupCopy)
            if ((Get-FileHash -LiteralPath $backupCopy).Hash -ne $stockEngine) { throw 'The original DFEngine changed during installation.' }
            $copy.Insert(0,[pscustomobject]@{Source=$backupCopy; Target=$backup})
        }
    }
    foreach ($file in $copy) { $directories.Add([IO.Path]::GetDirectoryName($file.Target)) }
    $needed = [Collections.Generic.HashSet[string]]::new([StringComparer]::OrdinalIgnoreCase)
    foreach ($dir in $directories) {
        while ($dir -ne $game -and ![IO.Directory]::Exists($dir)) {
            if ([IO.File]::Exists($dir)) { throw "A file blocks the required Juiced folder: $dir" }
            $null = $needed.Add($dir)
            $dir = [IO.Path]::GetDirectoryName($dir)
        }
    }
    Write-Output 'Installing Juiced Patch 9.3.2...'
    try {
        foreach ($dir in @($needed | Sort-Object Length)) {
            $null = [IO.Directory]::CreateDirectory($dir)
            $created.Add($dir)
        }
        foreach ($file in $copy) {
            [IO.File]::Move($file.Source,$file.Target)
            $added.Add($file.Target)
        }
        if ($replace) {
            if ([IO.File]::Exists($original)) {
                if ((Get-FileHash -LiteralPath $original).Hash -ne $stockEngine) { throw 'DFEngine changed during setup.' }
                [IO.File]::Replace($replace.Source,$original,[NullString]::Value)
            } else { [IO.File]::Move($replace.Source,$original) }
        }
    } catch {
        foreach ($path in $added) { [IO.File]::Delete($path) }
        for ($i = $created.Count - 1; $i -ge 0; $i--) { [IO.Directory]::Delete($created[$i],$false) }
        throw
    }
    Write-Output 'Juiced Patch 9.3.2 is installed. Removing Delirium later keeps Juiced installed.'
} finally {
    if ($zip) { $zip.Dispose() }
    if ($stream) { $stream.Dispose() }
    foreach ($path in [IO.Directory]::EnumerateFiles($temp)) { [IO.File]::Delete($path) }
    [IO.Directory]::Delete($temp,$false)
}
