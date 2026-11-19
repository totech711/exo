param(
    [string]$ToolsPath,
    [string]$GdbPath,
    [string]$JLinkPath,
    [switch]$SkipLibraries,
    [switch]$NoOpen
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot

function Get-VersionKey([string]$Path) {
    $parts = $Path -split '[\\/]'
    [array]::Reverse($parts)
    foreach ($part in $parts) {
        if ($part -match '^(?:tools_|JLink_V)?(\d+(?:\.\d+)*)([a-z]?)$') {
            $suffix = $Matches[2]
            $numbers = @($Matches[1] -split '\.')
            while ($numbers.Count -lt 4) { $numbers += '0' }
            return (($numbers | ForEach-Object { $_.PadLeft(8, '0') }) -join '.') + $suffix
        }
    }
    return '00000000'
}

function Select-Tool([string]$Label, [object[]]$Candidates, [string]$Override) {
    if ($Override) { $Candidates = @($Override) }
    $valid = @($Candidates | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } |
        Sort-Object -Unique | Sort-Object -Property @{ Expression = { Get-VersionKey $_ }; Descending = $true })
    if ($valid.Count -eq 0) { throw "Cannot find $Label. Install it or supply its path using this script's path options." }
    return (Resolve-Path -LiteralPath $valid[0]).Path.Replace('\', '/')
}

$roots = @('C:\Infineon\Tools', 'C:\ModusToolbox', "$env:USERPROFILE\ModusToolbox", "$env:USERPROFILE\Applications") |
    Where-Object { Test-Path -LiteralPath $_ -PathType Container }
$makeCandidates = @(foreach ($root in $roots) {
    Get-ChildItem -LiteralPath $root -Filter 'make.exe' -File -Recurse -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -match '[\\/]modus-shell[\\/]bin[\\/]make\.exe$' } |
        Select-Object -ExpandProperty FullName
})
$makeOverride = if ($ToolsPath) { Join-Path $ToolsPath 'modus-shell\bin\make.exe' } else { '' }
$make = Select-Tool 'ModusToolbox (-ToolsPath tools_X.Y)' $makeCandidates $makeOverride
$tools = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $make))
$bash = "$tools/modus-shell/bin/bash.exe"
if (!(Test-Path -LiteralPath $bash) -or !(Test-Path -LiteralPath "$tools/make/start.mk")) {
    throw 'Incomplete ModusToolbox installation: bash.exe or make/start.mk is missing.'
}

$gdbCandidates = @(foreach ($root in $roots) {
    Get-ChildItem -LiteralPath $root -Filter 'arm-none-eabi-gdb.exe' -File -Recurse -ErrorAction SilentlyContinue |
        Select-Object -ExpandProperty FullName
})
$onPath = Get-Command 'arm-none-eabi-gdb.exe' -ErrorAction SilentlyContinue
if ($onPath) { $gdbCandidates += $onPath.Source }
$gdb = Select-Tool 'ARM GCC/GDB (-GdbPath arm-none-eabi-gdb.exe)' $gdbCandidates $GdbPath
$compiler = Split-Path -Parent $gdb
foreach ($name in @('arm-none-eabi-gcc.exe', 'arm-none-eabi-objdump.exe', 'arm-none-eabi-nm.exe')) {
    if (!(Test-Path -LiteralPath "$compiler/$name")) { throw "Incomplete toolchain: $compiler/$name is missing." }
}

$jlinkRoots = @("$env:ProgramFiles\SEGGER", "${env:ProgramFiles(x86)}\SEGGER", 'C:\Infineon\Tools') |
    Where-Object { Test-Path -LiteralPath $_ -PathType Container }
$jlinkCandidates = @(foreach ($root in $jlinkRoots) {
    Get-ChildItem -LiteralPath $root -Filter 'JLinkGDBServerCL.exe' -File -Recurse -ErrorAction SilentlyContinue |
        Select-Object -ExpandProperty FullName
})
$jlink = Select-Tool 'SEGGER J-Link (-JLinkPath JLinkGDBServerCL.exe)' $jlinkCandidates $JLinkPath

$paths = @{
    '@TOOLS@' = $tools.Replace('\', '/'); '@COMPILER@' = $compiler.Replace('\', '/')
    '@GCCROOT@' = (Split-Path -Parent $compiler).Replace('\', '/')
    '@GDB@' = $gdb; '@JLINK@' = $jlink; '@MAKE@' = $make; '@BASH@' = $bash.Replace('\', '/')
}
$json = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'workspace-template.json') -Raw
foreach ($token in $paths.Keys) {
    $json = $json.Replace(('"' + $token + '"'), (ConvertTo-Json -InputObject $paths[$token] -Compress))
}
if ($json -match '@[A-Z]+@') { throw 'Unresolved workspace template token.' }
$workspace = $json | ConvertFrom-Json
$destination = Join-Path $projectRoot 'exo.local.code-workspace'
if (Test-Path -LiteralPath $destination) {
    $backup = $destination + '.' + [guid]::NewGuid().ToString() + '.bak'
    Copy-Item -LiteralPath $destination -Destination $backup
    Write-Host "Backed up existing workspace: $backup"
}
[IO.File]::WriteAllText($destination, $json, [Text.UTF8Encoding]::new($false))
Write-Host "TOOLS: $tools`nGDB: $gdb`nJLINK: $jlink"

if (!$SkipLibraries) {
    # One "Exo: Get libraries <project>" task per board project (robot, glove).
    $libTasks = @($workspace.tasks.tasks | Where-Object { $_.label -like 'Exo: Get libraries *' })
    if ($libTasks.Count -eq 0) { throw 'Workspace template has no "Exo: Get libraries" tasks.' }
    foreach ($task in $libTasks) {
        $cwd = $task.options.cwd.Replace('${workspaceFolder:exo}', $projectRoot)
        Write-Host "Running $($task.label) in $cwd"
        $saved = @{}
        Push-Location $cwd
        try {
            foreach ($property in $task.options.env.PSObject.Properties) {
                $saved[$property.Name] = [Environment]::GetEnvironmentVariable($property.Name, 'Process')
                [Environment]::SetEnvironmentVariable($property.Name, $property.Value, 'Process')
            }
            $task.args[2] | & $task.command --norc -s
            if ($LASTEXITCODE -ne 0) { throw "make getlibs failed in $cwd (exit $LASTEXITCODE). Workspace saved; fix the reported error and rerun setup." }
        } finally {
            foreach ($name in $saved.Keys) { [Environment]::SetEnvironmentVariable($name, $saved[$name], 'Process') }
            Pop-Location
        }
    }
}
Write-Host "Ready: $destination`nSelect Exo: Launch robot (JLink) or Exo: Launch glove (JLink), then F5. F5 again continues past main."
if (!$NoOpen) {
    if (Get-Command code -ErrorAction SilentlyContinue) { & code $destination }
    else { Write-Host 'In VS Code, use File > Open Workspace from File and select the file above.' }
}
