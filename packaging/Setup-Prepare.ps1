[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$GameDir,
    [Parameter(Mandatory)][string]$GtaIV,
    [Parameter(Mandatory)][string]$Data,
    [switch]$IncludeJuiced
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12

& (Join-Path $PSScriptRoot 'Manage-Mod.ps1') -GameDir $GameDir -CheckGame -IncludeJuiced:$IncludeJuiced
$info = (Get-Item -LiteralPath (Join-Path $GtaIV 'GTAIV.exe')).VersionInfo
$version = '{0}.{1}.{2}.{3}' -f $info.FileMajorPart,$info.FileMinorPart,$info.FileBuildPart,$info.FilePrivatePart
if ($version -notin '1.2.0.59','1.0.8.0' -or !(Test-Path -LiteralPath (Join-Path $GtaIV 'pc') -PathType Container)) {
    throw "Select the PC installation of GTA IV version 1.2.0.59 or 1.0.8.0. The selected executable reports $version."
}

# The Win32 setup starts 32-bit Windows PowerShell, so SystemDirectory refers to the x86 runtime.
function Test-Runtime {
    foreach ($name in 'msvcp140.dll','vcruntime140.dll') {
        $lib = Get-Item -LiteralPath (Join-Path ([Environment]::SystemDirectory) $name) -ErrorAction SilentlyContinue
        if (!$lib) { return $false }
        $v = $lib.VersionInfo
        if ([version]::new($v.FileMajorPart,$v.FileMinorPart,$v.FileBuildPart,$v.FilePrivatePart) -lt [version]'14.51.36231.0') { return $false }
    }
    return $true
}
if (!(Test-Runtime)) {
    Write-Output 'Downloading the Microsoft Visual C++ x86 runtime...'
    $redist = Join-Path $PSScriptRoot 'vc_redist.x86.exe'
    Invoke-WebRequest -UseBasicParsing 'https://aka.ms/vc14/vc_redist.x86.exe' -OutFile $redist
    $signature = Get-AuthenticodeSignature -LiteralPath $redist
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.GetNameInfo([Security.Cryptography.X509Certificates.X509NameType]::SimpleName,$false) -ne 'Microsoft Corporation') {
        throw "Windows could not verify Microsoft's signature on the runtime installer."
    }
    Write-Output 'Installing the Microsoft Visual C++ x86 runtime...'
    $redistProcess = Start-Process -FilePath $redist -ArgumentList '/install','/passive','/norestart' -Wait -PassThru
    if ($redistProcess.ExitCode -notin 0,1638,3010) { throw "Microsoft's runtime installer returned $($redistProcess.ExitCode)." }
    if (!(Test-Runtime)) { throw 'The x86 runtime is still unavailable. Restart Windows and run setup again.' }
    if ($redistProcess.ExitCode -eq 3010) { Write-Output 'Restart Windows before starting the game.' }
}

$missing = @('build.txt','character.xrt','taskparams.txt') | Where-Object {
    $file = Get-Item -LiteralPath (Join-Path $Data $_) -ErrorAction SilentlyContinue
    !$file -or $file.PSIsContainer -or $file.Length -eq 0
}
if ($missing) {
    Write-Output 'Preparing GTA IV character data. The first download is about 159 MiB...'
    & (Join-Path $PSScriptRoot 'prepare-data.ps1') -GtaIV $GtaIV -OutputDir $Data
}
