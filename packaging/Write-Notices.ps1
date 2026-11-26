[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Cargo,
    [Parameter(Mandatory)][string]$SourceDir,
    [Parameter(Mandatory)][string]$Destination
)

$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression
Add-Type -AssemblyName System.IO.Compression.FileSystem
$tree = & $Cargo tree --manifest-path (Join-Path $SourceDir 'Cargo.toml') --locked --offline --target i686-pc-windows-msvc -p delirium-sdk --edges normal,build --prefix none --format '{p}|{l}'
if ($LASTEXITCODE -ne 0) { throw 'Could not enumerate locked Delirium dependencies.' }
$registry = @(Get-ChildItem -LiteralPath (Join-Path $env:CARGO_HOME 'registry/src') -Directory)
$seen = @{}
$lines = [Collections.Generic.List[string]]::new()
$zip = [IO.Compression.ZipArchive]::new([IO.File]::Create($Destination), [IO.Compression.ZipArchiveMode]::Create)
try {
    foreach ($record in $tree) {
        if ($record -notmatch '^([\w-]+) v([\w.+-]+)[^|]*\|(.+?)(?: \(\*\))?$') { throw "Unexpected cargo tree output: $record" }
        $name,$version,$license = $Matches[1],$Matches[2],$Matches[3]
        $key = "$name-$version"
        if ($seen[$key] -or $name -in 'delirium','delirium-data','delirium-sdk') { continue }
        $seen[$key] = $true
        $crate = $registry | ForEach-Object { Join-Path $_.FullName $key } | Where-Object { Test-Path -LiteralPath $_ -PathType Container } | Select-Object -First 1
        if (!$crate) { throw "The Cargo source for $key is missing." }
        $lines.Add("$name $version | $license | https://crates.io/crates/$name/$version")
        $notices = @(Get-ChildItem -LiteralPath $crate | Where-Object Name -match '^(COPYING|COPYRIGHT|LICENSE|LICENCE|NOTICE|UNLICENSE)')
        if (!$notices.Count) {
            # mutants' published proc-macro crate omits the repository license.
            # Its .cargo_vcs_info.json identifies the exact upstream commit.
            if ($key -ne 'mutants-0.0.3') { throw "License documents are missing for $key." }
            $null = [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip, (Join-Path $PSScriptRoot 'LICENSE-mutants'), "$key/LICENSE")
        }
        foreach ($entry in $notices) {
            $files = if ($entry.PSIsContainer) { Get-ChildItem -LiteralPath $entry.FullName -File -Recurse } else { $entry }
            foreach ($file in $files) {
                $relative = $file.FullName.Substring($crate.Length + 1).Replace('\','/')
                $null = [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip, $file.FullName, "$key/$relative")
            }
        }
    }
    $sysroot = & rustc --print sysroot
    if ($LASTEXITCODE -ne 0) { throw 'Could not locate the Rust runtime notices.' }
    $runtimeDocs = Join-Path $sysroot 'share/doc/rust'
    foreach ($item in @(Get-ChildItem -LiteralPath (Join-Path $runtimeDocs 'licenses') -File) + @(Get-Item -LiteralPath (Join-Path $runtimeDocs 'COPYRIGHT-library.html'))) {
        $null = [IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip, $item.FullName, "Rust-runtime/$($item.Name)")
    }
    $index = [IO.StreamWriter]::new($zip.CreateEntry('Dependencies.txt').Open())
    try { foreach ($line in ($lines | Sort-Object)) { $index.WriteLine($line) } } finally { $index.Dispose() }
} finally { $zip.Dispose() }
