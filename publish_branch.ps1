# Run in a normal PowerShell with GitHub access. Creates/pushes only a new branch.
[CmdletBinding()]
param([string]$Branch = 'improve/control-frequency-20261201')
$ErrorActionPreference = 'Stop'
$sourceRoot = $PSScriptRoot
$publishRoot = Join-Path ([IO.Path]::GetTempPath()) ('COSRM-publish-' + [guid]::NewGuid().ToString('N'))
$publishRoot = [IO.Path]::GetFullPath($publishRoot)
if (Test-Path -LiteralPath $publishRoot) { throw 'Publish directory must be new.' }
& git clone 'https://github.com/farfnir3/COSRM-pkg.git' $publishRoot
if ($LASTEXITCODE -ne 0) { throw 'Clone failed. Check GitHub access/proxy/login.' }
function Invoke-RepoGit {
    param([string[]]$GitArgs)
    & git -C $publishRoot @GitArgs
    if ($LASTEXITCODE -ne 0) { throw ('git failed: ' + ($GitArgs -join ' ')) }
}
Invoke-RepoGit -GitArgs @('switch', '-c', $Branch)
$hostRelative = 'jetson_code/COSRM-pkg-master'
$hostDestination = Join-Path $publishRoot $hostRelative
New-Item -ItemType Directory -Force -Path $hostDestination | Out-Null
# Preserve upstream history while using the same two-part layout as this project.
foreach ($package in @('keyboard_func', 'motor_angle', 'serial', 'step_motor_control', 'stm32_serial')) {
    $oldPath = [IO.Path]::GetFullPath((Join-Path $publishRoot $package))
    $newPath = [IO.Path]::GetFullPath((Join-Path $hostDestination $package))
    if (!$oldPath.StartsWith($publishRoot + [IO.Path]::DirectorySeparatorChar) -or
        !$newPath.StartsWith($publishRoot + [IO.Path]::DirectorySeparatorChar)) { throw 'Invalid move path.' }
    if (Test-Path -LiteralPath $oldPath) {
        Invoke-RepoGit -GitArgs @('mv', '--', $package, "$hostRelative/$package")
    }
}
$excludedFiles = @('*.zip','*.7z','*.rar','*.o','*.obj','*.d','*.crf','*.axf','*.hex','*.bin','*.elf',
    '*.map','*.lst','*.lnp','*.dep','*.htm','*.log','*.lock','*.uvguix.*','*.uvoptx','*.pyc')
foreach ($relative in @('jetson_code/COSRM-pkg-master','stm32_code/main_ver/fdcan_h730','tests')) {
    $from = Join-Path $sourceRoot $relative
    $to = Join-Path $publishRoot $relative
    & robocopy $from $to /E /XD .git .vscode __pycache__ build install log /XF $excludedFiles /NFL /NDL /NJH /NJS
    if ($LASTEXITCODE -ge 8) { throw "Copy failed: $relative" }
}
Copy-Item -LiteralPath (Join-Path $sourceRoot 'stm32_code/main_ver/fdcan.md') -Destination (Join-Path $publishRoot 'stm32_code/main_ver/fdcan.md')
# Preserve any existing repository ignore rules.
Get-Content -LiteralPath (Join-Path $sourceRoot '.gitignore') | Add-Content -LiteralPath (Join-Path $publishRoot '.gitignore')
foreach ($file in @('CONTROL_FREQUENCY.md','publish_branch.ps1')) {
    Copy-Item -LiteralPath (Join-Path $sourceRoot $file) -Destination (Join-Path $publishRoot $file)
}
Invoke-RepoGit -GitArgs @('add', '--', '.gitignore', 'jetson_code', 'stm32_code', 'tests', 'CONTROL_FREQUENCY.md', 'publish_branch.ps1')
Invoke-RepoGit -GitArgs @('diff', '--cached', '--stat')
Invoke-RepoGit -GitArgs @('commit', '-m', 'Improve nine-motor command and feedback scheduling without changing FDCAN commands')
Invoke-RepoGit -GitArgs @('push', '-u', 'origin', $Branch)
Write-Host "Pushed branch: $Branch"
Write-Host "Checkout: $publishRoot"
