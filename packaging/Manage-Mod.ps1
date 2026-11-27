[CmdletBinding(DefaultParameterSetName='Install')]
param(
    [Parameter(Mandatory)][string]$GameDir,
    [Parameter(ParameterSetName='Install')][string]$GtaIV,
    [Parameter(ParameterSetName='Install')][string]$Data,
    [Parameter(ParameterSetName='Install')][switch]$InstallLoader,
    [Parameter(ParameterSetName='Install')][string]$LoaderArchive,
    [Parameter(ParameterSetName='Install')][Parameter(ParameterSetName='Check')][switch]$IncludeJuiced,
    [Parameter(ParameterSetName='Install')][string]$JuicedArchive,
    [Parameter(ParameterSetName='Install')][switch]$PreparedDataOnly,
    [Parameter(ParameterSetName='Check',Mandatory)][switch]$CheckGame,
    [Parameter(ParameterSetName='Remove',Mandatory)][switch]$Uninstall
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
$game = (Get-Item -LiteralPath $GameDir).FullName
$receipt = Join-Path $game 'SR2Delirium.install.json'
$scripts = Join-Path $game 'scripts'
$allowed = @('scripts/SR2Delirium.asi','delirium_physics.dll','SR2Delirium.ini','dinput8.dll')

function Digest([string]$File) { (Get-FileHash -Algorithm SHA256 -LiteralPath $File).Hash }
function Assert-JuicedInstalled {
    & (Join-Path $PSScriptRoot 'sr2_verify_build.exe') --juiced (Join-Path $game 'DFEngine.dll')
    if ($LASTEXITCODE -ne 0 -or !(Test-Path -LiteralPath (Join-Path $game 'juiced.ini') -PathType Leaf)) {
        throw 'Juiced Patch is required. Choose Install with Juiced in the Windows installer, or add -IncludeJuiced to the portable install command.'
    }
}
if (!$Uninstall) {
    & (Join-Path $PSScriptRoot 'sr2_verify_build.exe') (Join-Path $game 'SR2_pc.exe')
    if ($LASTEXITCODE -eq 1) { throw 'This executable has an unrecognized physics build. Select an original, fully updated Saints Row 2 PC 1.2 installation.' }
    if ($LASTEXITCODE -ne 0) { throw 'Setup could not read the Saints Row 2 executable. Check the selected game folder.' }
    if (!$IncludeJuiced -and !$JuicedArchive) { Assert-JuicedInstalled }
    if ($CheckGame) { return }
}
function Reject-Link([string]$File) {
    if ((Test-Path -LiteralPath $File) -and ((Get-Item -Force -LiteralPath $File).Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Select the physical installation path. Linked entry: $File"
    }
}
function Set-Receipt($Hashes,[bool]$CreatedScripts) {
    $text = [ordered]@{Product='SR2Delirium'; Schema=1; CreatedScripts=$CreatedScripts; Files=$Hashes} | ConvertTo-Json -Depth 4
    $tmp = Join-Path $game ('SR2Delirium.' + [Guid]::NewGuid().ToString('N') + '.tmp')
    try {
        [IO.File]::WriteAllText($tmp, $text, [Text.UTF8Encoding]::new($false))
        if ([IO.File]::Exists($receipt)) { [IO.File]::Replace($tmp,$receipt,[NullString]::Value) } else { [IO.File]::Move($tmp,$receipt) }
    } finally { if ([IO.File]::Exists($tmp)) { [IO.File]::Delete($tmp) } }
}
function Get-Loader([string]$Folder) {
    $zipHash = '2E53D6029936F0BB8BEBBDD456ED7038E8F741EC2725E126ED4C9AD0DD31D96A'
    $dllHash = '9223BC8EB76E7A5C896806FBFB0433B1A29A36123C8D3034E76A820CEB858780'
    $archive = $LoaderArchive
    if (!$archive) {
        $archive = Join-Path $Folder 'loader.zip'
        Invoke-WebRequest -UseBasicParsing -Uri 'https://github.com/ThirteenAG/Ultimate-ASI-Loader/releases/download/v10.0.5/Ultimate-ASI-Loader-NoPDB.zip' -OutFile $archive
    }
    if ((Digest $archive) -ne $zipHash) { throw 'The x86 Ultimate ASI Loader archive failed its SHA-256 check.' }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $zip = [IO.Compression.ZipFile]::OpenRead((Get-Item -LiteralPath $archive).FullName)
    $out = Join-Path $Folder 'dinput8.dll'
    try {
        $entry = $zip.GetEntry('dinput8.dll')
        if (!$entry) { throw 'The x86 loader is missing from its archive.' }
        [IO.Compression.ZipFileExtensions]::ExtractToFile($entry,$out)
    } finally { $zip.Dispose() }
    if ((Digest $out) -ne $dllHash) { throw 'The extracted x86 loader failed its SHA-256 check.' }
    return $out
}
function Get-Settings([string]$File) {
    $result = @{}
    $section = ''
    if (Test-Path -LiteralPath $File -PathType Leaf) {
        foreach ($line in (Get-Content -LiteralPath $File)) {
            if ($line -match '^\s*\[([^\]]+)\]') { $section=$Matches[1]; continue }
            if ($section -eq 'Delirium' -and $line -match '^\s*(GTAIV|Data)\s*=\s*(.+?)\s*$') {
                $result[$Matches[1]] = $Matches[2].Trim('"')
            }
        }
    }
    return $result
}
function Write-Settings([string]$Target,[string]$Existing,[string]$GamePath,[string]$DataPath) {
    $lines = [Collections.Generic.List[string]]::new()
    if ([IO.File]::Exists($Existing)) {
        $lines.AddRange([string[]]@(Get-Content -LiteralPath $Existing))
    }
    $start = -1
    $end = $lines.Count
    for ($i = 0; $i -lt $lines.Count; $i++) {
        if ($lines[$i] -match '^\s*\[([^\]]+)\]') {
            if ($start -ge 0) { $end = $i; break }
            if ($Matches[1] -eq 'Delirium') { $start = $i }
        }
    }
    if ($start -lt 0) {
        $start = $lines.Count
        $lines.Add('[Delirium]')
        $end = $lines.Count
    }
    $settings = [ordered]@{ GTAIV=$GamePath; Data=$DataPath; RagdollKey='121' }
    $present = @{}
    for ($i = $start + 1; $i -lt $end; $i++) {
        if ($lines[$i] -match '^\s*(GTAIV|Data|RagdollKey)\s*=') {
            $key = $Matches[1]
            $present[$key] = $true
            if ($key -ne 'RagdollKey') { $lines[$i] = "$key=$($settings[$key])" }
        }
    }
    foreach ($key in $settings.Keys) {
        if (!$present.ContainsKey($key)) {
            $lines.Insert($end, "$key=$($settings[$key])")
            $end++
        }
    }
    [IO.File]::WriteAllLines($Target,$lines,[Text.Encoding]::Unicode)
}

Reject-Link $game
Reject-Link $receipt
Reject-Link $scripts
foreach ($name in $allowed) { Reject-Link (Join-Path $game $name) }
$hash = [Security.Cryptography.SHA256]::Create()
try { $lockKey = [BitConverter]::ToString($hash.ComputeHash([Text.Encoding]::Unicode.GetBytes($game.ToUpperInvariant()))).Replace('-','') }
finally { $hash.Dispose() }
$mutex = [Threading.Mutex]::new($false, "Local\SR2Delirium-$lockKey")
$locked = $false
$scratch = $null
try {
    try { $locked = $mutex.WaitOne(0) } catch [Threading.AbandonedMutexException] { $locked = $true }
    if (!$locked) { throw 'Another install or uninstall is using this game directory.' }
    $owned = @{}
    $madeScripts = !(Test-Path -LiteralPath $scripts)
    if ([IO.File]::Exists($receipt)) {
        $record = Get-Content -Raw -LiteralPath $receipt | ConvertFrom-Json
        if ($record.Product -ne 'SR2Delirium' -or $record.Schema -ne 1) { throw 'The existing install receipt has an unknown format.' }
        $madeScripts = [bool]$record.CreatedScripts
        foreach ($item in $record.Files.PSObject.Properties) {
            if ($item.Name -notin $allowed -or @($item.Value | Where-Object { $_ -notmatch '^[0-9a-f]{64}$' }).Count) {
                throw 'The install receipt contains an invalid file record.'
            }
            $owned[$item.Name] = @($item.Value)
        }
    }
    if ($Uninstall) {
        if (![IO.File]::Exists($receipt)) { Write-Output 'This installer has no recorded files in this directory.'; return }
        foreach ($name in @($owned.Keys)) {
            $path = Join-Path $game $name
            if ([IO.File]::Exists($path)) {
                if ((Digest $path) -notin $owned[$name]) { Write-Output "Preserved modified file: $name"; continue }
                [IO.File]::Delete($path)
            }
            $owned.Remove($name)
        }
        if ($owned.Count) { Set-Receipt $owned $madeScripts } else {
            if ($madeScripts -and [IO.Directory]::Exists($scripts) -and !(Get-ChildItem -Force -LiteralPath $scripts | Select-Object -First 1)) {
                [IO.Directory]::Delete($scripts,$false)
            }
            [IO.File]::Delete($receipt)
        }
        Write-Output 'Removed the recorded, unmodified mod files. Private GTA IV exports remain available.'
        return
    }

    $sources = [ordered]@{}
    foreach ($name in @('delirium_physics.dll','scripts/SR2Delirium.asi')) {
        $sources[$name] = (Get-Item -LiteralPath (Join-Path $PSScriptRoot $name)).FullName
    }
    $config = Join-Path $game 'SR2Delirium.ini'
    $saved = Get-Settings $config
    $custom = $PSBoundParameters.ContainsKey('GtaIV') -or $PSBoundParameters.ContainsKey('Data')
    if (!$GtaIV) {
        $GtaIV = if ($saved.GTAIV) { [IO.Path]::Combine($game,$saved.GTAIV) } else { Join-Path (Split-Path -Parent $game) 'Grand Theft Auto IV/GTAIV' }
    }
    if (!$Data) {
        $Data = if ($saved.Data) { [IO.Path]::Combine($game,$saved.Data) } else { Join-Path $env:LOCALAPPDATA 'SR2Delirium/data' }
    }
    $GtaIV = (Get-Item -LiteralPath $GtaIV).FullName
    $Data = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Data)
    $scratch = [IO.Directory]::CreateDirectory((Join-Path $game ('SR2Delirium-stage-' + [Guid]::NewGuid().ToString('N')))).FullName
    $sameSettings = $saved.GTAIV -and $saved.Data -and
        ([IO.Path]::GetFullPath([IO.Path]::Combine($game,$saved.GTAIV)) -eq $GtaIV) -and
        ([IO.Path]::GetFullPath([IO.Path]::Combine($game,$saved.Data)) -eq $Data)
    if (![IO.File]::Exists($config) -or ($custom -and !$sameSettings)) {
        $newConfig = Join-Path $scratch 'config.ini'
        $configBase = if ([IO.File]::Exists($config)) { Digest $config }
        Write-Settings $newConfig $config $GtaIV $Data
        $sources['SR2Delirium.ini'] = $newConfig
    }
    $loader = Join-Path $game 'dinput8.dll'
    $existingLoader = [IO.File]::Exists($loader) -or (Get-ChildItem -File -Filter '*.dll' -LiteralPath $game |
            Where-Object { $_.VersionInfo.ProductName -eq 'Ultimate-ASI-Loader' } | Select-Object -First 1)
    if (($InstallLoader -or $LoaderArchive) -and !$existingLoader) { $sources['dinput8.dll'] = Get-Loader $scratch }

    # The receipt records both old and upcoming hashes during a transaction.
    # After interruption, retrying or uninstalling recognises either version.
    $pending = $owned.Clone()
    $final = $owned.Clone()
    $copies = @()
    foreach ($name in $sources.Keys) {
        $path = Join-Path $game $name
        $new = Digest $sources[$name]
        if ([IO.File]::Exists($path)) {
            $current = Digest $path
            if ($current -eq $new) {
                if ($owned.ContainsKey($name)) { $final[$name] = @($new) }
                continue
            }
            if (!$owned.ContainsKey($name) -or $current -notin $owned[$name]) {
                if ($name -eq 'SR2Delirium.ini' -and $custom -and $owned.ContainsKey($name) -and $current -eq $configBase) {
                    # The player edited this installer-created INI. Update only
                    # its paths and keep the edited file protected on uninstall.
                    $copies += $name
                    continue
                }
                throw "Preserved existing $path. It differs from this package or was changed after setup."
            }
        }
        $pending[$name] = @(@($owned[$name]) + @($new) | Where-Object { $_ } | Select-Object -Unique)
        $final[$name] = @($new)
        $copies += $name
    }
    $missing = @('build.txt','character.xrt','taskparams.txt') | Where-Object {
        $file = Join-Path $Data $_
        !(Test-Path -LiteralPath $file -PathType Leaf) -or (Get-Item -LiteralPath $file).Length -eq 0
    }
    if ($missing) {
        if ($PreparedDataOnly) { throw 'The prepared GTA IV data is incomplete. Run setup again to prepare it.' }
        & (Join-Path $PSScriptRoot 'prepare-data.ps1') -GtaIV $GtaIV -OutputDir $Data
    }
    if ($IncludeJuiced -or $JuicedArchive) {
        & (Join-Path $PSScriptRoot 'Install-Juiced.ps1') -GameDir $game -Stage $scratch -Archive $JuicedArchive
        Assert-JuicedInstalled
    }
    Set-Receipt $pending $madeScripts
    $null = [IO.Directory]::CreateDirectory($scripts)
    # Publish the ASI after the DLL and configuration it uses.
    foreach ($name in @($copies | Where-Object { $_ -ne 'scripts/SR2Delirium.asi' }) + @($copies | Where-Object { $_ -eq 'scripts/SR2Delirium.asi' })) {
        $tmp = Join-Path $scratch 'next-file'
        [IO.File]::Copy($sources[$name],$tmp,$true)
        $path = Join-Path $game $name
        if ([IO.File]::Exists($path)) { [IO.File]::Replace($tmp,$path,[NullString]::Value) } else { [IO.File]::Move($tmp,$path) }
    }
    Set-Receipt $final $madeScripts
    Write-Output "Installed in $game"
    if (!$existingLoader -and ![IO.File]::Exists($loader)) { Write-Output 'Use your existing ASI loader, or rerun with -InstallLoader for the pinned x86 loader.' }
} finally {
    if ($scratch) {
        foreach ($name in 'loader.zip','dinput8.dll','config.ini','next-file') {
            $file = Join-Path $scratch $name
            if ([IO.File]::Exists($file)) { [IO.File]::Delete($file) }
        }
        [IO.Directory]::Delete($scratch,$false)
    }
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
}
