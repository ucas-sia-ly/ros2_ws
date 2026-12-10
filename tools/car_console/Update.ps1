param([string]$Package, [switch]$NoStart)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
$root = $PSScriptRoot
if (!$Package) { $Package = (Read-Host 'ZIP path').Trim('"') }
$Package = (Resolve-Path -LiteralPath $Package).Path
$stage = Join-Path ([IO.Path]::GetTempPath()) ('CarConsoleUpdate-' + [Guid]::NewGuid())
$managed = @('console','robot','web','runtime','third_party','LICENSE','NOTICE','README.md','requirements.txt','icon.svg','start.cmd','stop.cmd','start.vbs','update.cmd','Update.ps1','portable.json','使用说明.txt')
$backup = Join-Path $root ('backups\' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
$moved = @()
try {
    New-Item -ItemType Directory -Path $stage | Out-Null
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $zip = [IO.Compression.ZipFile]::OpenRead($Package)
    try {
        foreach ($entry in $zip.Entries) {
            $path = [IO.Path]::GetFullPath((Join-Path $stage $entry.FullName))
            if (!$path.StartsWith($stage + '\', [StringComparison]::OrdinalIgnoreCase)) { throw 'Invalid ZIP path' }
        }
    } finally { $zip.Dispose() }
    [IO.Compression.ZipFile]::ExtractToDirectory($Package, $stage)
    $source = Join-Path $stage 'CarConsole'
    $meta = Get-Content -Raw -Encoding UTF8 (Join-Path $source 'portable.json') | ConvertFrom-Json
    if ($meta.app -ne 'car-desktop-console' -or $meta.platform -ne 'windows-amd64') { throw 'Wrong update package' }
    if (!(Test-Path (Join-Path $source 'runtime\python.exe'))) { throw 'Runtime missing from package' }
    & "$root\runtime\python.exe" -m console.windows_launcher --stop
    if ($LASTEXITCODE -ne 0) { throw 'Please stop the service before updating' }
    New-Item -ItemType Directory -Path $backup | Out-Null
    foreach ($name in $managed) {
        $target = Join-Path $root $name
        if (Test-Path -LiteralPath $target) {
            Move-Item -LiteralPath $target -Destination (Join-Path $backup $name)
            $moved += $name
        }
        $next = Join-Path $source $name
        if (Test-Path -LiteralPath $next) { Copy-Item -LiteralPath $next -Destination $target -Recurse }
    }
    Write-Host 'Updated. Connection configuration and records in data were preserved.'
    if (!$NoStart) { Start-Process -FilePath 'wscript.exe' -ArgumentList ('"' + $root + '\start.vbs"') -WorkingDirectory $root }
} catch {
    foreach ($name in $moved) {
        $old = Join-Path $backup $name
        $target = Join-Path $root $name
        if (Test-Path -LiteralPath $target) { Remove-Item -LiteralPath $target -Recurse -Force }
        if (Test-Path -LiteralPath $old) { Move-Item -LiteralPath $old -Destination $target }
    }
    throw
} finally {
    if (Test-Path -LiteralPath $stage) { Remove-Item -LiteralPath $stage -Recurse -Force }
}
