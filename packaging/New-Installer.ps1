[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Package,
    [Parameter(Mandatory)][string]$Output
)
$ErrorActionPreference = 'Stop'
$Package = (Get-Item -LiteralPath $Package).FullName
$Output = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
if ($PSVersionTable.PSEdition -eq 'Core') {
    # The Win32 Framework compiler and its reflection-only verifier use the desktop CLR.
    & (Join-Path $env:WINDIR 'System32/WindowsPowerShell/v1.0/powershell.exe') -NoProfile -NonInteractive -ExecutionPolicy RemoteSigned -File $PSCommandPath -Package $Package -Output $Output
    if ($LASTEXITCODE -ne 0) { throw 'Windows installer build or verification failed.' }
    return
}
$compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework/v4.0.30319/csc.exe'
$temp = Join-Path ([IO.Path]::GetDirectoryName($Output)) ([Guid]::NewGuid().ToString('N') + '.exe')
try {
    $argsForCompiler = @('/nologo','/noconfig','/warnaserror+','/optimize+','/target:winexe','/platform:x86',
        '/r:System.dll','/r:System.Core.dll','/r:System.Drawing.dll','/r:System.Windows.Forms.dll','/r:System.IO.Compression.dll',
        "/out:$temp","/win32manifest:$PSScriptRoot\Setup.manifest","/resource:$Package,SR2Delirium.Package.zip",
        "/resource:$PSScriptRoot\Setup-Prepare.ps1,SR2Delirium.Prepare.ps1",
        "$PSScriptRoot\Setup.cs","$PSScriptRoot\SetupWindow.cs","$PSScriptRoot\GameFolders.cs")
    & $compiler @argsForCompiler
    if ($LASTEXITCODE -ne 0) { throw 'Windows installer compilation failed.' }
    $image = [Reflection.Assembly]::ReflectionOnlyLoad([IO.File]::ReadAllBytes($temp))
    $payload = $image.GetManifestResourceStream('SR2Delirium.Package.zip')
    try { $digest = (Get-FileHash -InputStream $payload -Algorithm SHA256).Hash } finally { $payload.Dispose() }
    if ($digest -ne (Get-FileHash -LiteralPath $Package -Algorithm SHA256).Hash) { throw 'The embedded Windows package differs from the verified ZIP.' }
    if ([IO.File]::Exists($Output)) { [IO.File]::Replace($temp,$Output,[NullString]::Value) } else { [IO.File]::Move($temp,$Output) }
    Write-Output "Verified Windows installer at $Output"
} finally { if ([IO.File]::Exists($temp)) { [IO.File]::Delete($temp) } }
