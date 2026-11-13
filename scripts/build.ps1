[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Preset = 'Debug',
    [switch]$Rebuild,
    [string]$BundlePath = $env:CUBE_BUNDLE_PATH,
    [string]$StArmBin = $env:EI_STARM_BIN,
    [string]$CMakeBin = $env:EI_CMAKE_BIN,
    [string]$NinjaBin = $env:EI_NINJA_BIN,
    [ValidateRange(1, 256)]
    [int]$Jobs = [Environment]::ProcessorCount,
    [switch]$CheckOnly
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$versions = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'toolchain-versions.json') -Raw | ConvertFrom-Json
$originalPath = $env:PATH
$pushedLocation = $false

function Resolve-Tool {
    param([string]$Bin, [string]$Exe, [string]$Family, [string]$BundleVersion)
    if ($Bin) {
        $candidate = Join-Path $Bin $Exe
        if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) {
            throw "Tool not found: $candidate. Supply a bin directory, not an executable path."
        }
        return (Resolve-Path -LiteralPath $candidate).ProviderPath
    }
    # An explicitly supplied bundle root must not silently fall back to another installation.
    if ($BundlePath) {
        $candidate = Join-Path $BundlePath "$Family/$BundleVersion/bin/$Exe"
        if (-not (Test-Path -LiteralPath $candidate -PathType Leaf)) {
            throw "Tool not found: $candidate. BundlePath must point to the bundles directory."
        }
        return (Resolve-Path -LiteralPath $candidate).ProviderPath
    }
    $command = Get-Command $Exe -CommandType Application -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($command) { return $command.Source }
    if ($env:LOCALAPPDATA) {
        $candidate = Join-Path $env:LOCALAPPDATA "stm32cube/bundles/$Family/$BundleVersion/bin/$Exe"
        if (Test-Path -LiteralPath $candidate -PathType Leaf) {
            return (Resolve-Path -LiteralPath $candidate).ProviderPath
        }
    }
    throw "Cannot find $Exe ($BundleVersion). Install the pinned STM32Cube bundle, use -BundlePath, or set the corresponding EI_*_BIN variable. See README.md."
}

function Get-ToolVersion {
    param([string]$Exe, [string]$Expected, [string]$Pattern)
    $output = (& $Exe --version 2>&1 | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw "Version check failed for ${Exe}: $output" }
    $match = [regex]::Match($output, $Pattern)
    if (-not $match.Success -or $match.Groups[1].Value -ne $Expected) {
        throw "Expected version $Expected for $Exe, but got: $output"
    }
    return $output
}

function Invoke-CMake {
    param([string[]]$Arguments)
    & $cmake @Arguments
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

try {
    $clang = Resolve-Tool $StArmBin 'starm-clang.exe' 'st-arm-clang' $versions.stArmClang.bundle
    $cmake = Resolve-Tool $CMakeBin 'cmake.exe' 'cmake' $versions.cmake.bundle
    $ninja = Resolve-Tool $NinjaBin 'ninja.exe' 'ninja' $versions.ninja.bundle
    $clangBin = Split-Path -Parent $clang
    $clangCpp = Join-Path $clangBin 'starm-clang++.exe'
    foreach ($name in @('starm-clang++.exe', 'starm-ar.exe', 'starm-ranlib.exe')) {
        if (-not (Test-Path -LiteralPath (Join-Path $clangBin $name) -PathType Leaf)) {
            throw "Incomplete ST ARM Clang installation: missing $name in $clangBin."
        }
    }
    $clangVersion = Get-ToolVersion $clang $versions.stArmClang.version 'clang version ([0-9.]+)'
    $cppVersion = Get-ToolVersion $clangCpp $versions.stArmClang.version 'clang version ([0-9.]+)'
    foreach ($output in @($clangVersion, $cppVersion)) {
        if (-not $output.Contains('STMicroelectronics Arm Clang Toolchain') -or
            -not $output.Contains("[$($versions.stArmClang.release)]")) {
            throw "Expected ST ARM Clang release $($versions.stArmClang.release), but got: $output"
        }
    }
    $null = Get-ToolVersion $cmake $versions.cmake.version 'cmake version ([0-9.]+)'
    $null = Get-ToolVersion $ninja $versions.ninja.version '^([0-9.]+)'
    Write-Host "ST ARM Clang: $clang"
    Write-Host "CMake:        $cmake"
    Write-Host "Ninja:        $ninja"
    if ($CheckOnly) {
        Write-Host 'Toolchain checks passed. No build files were changed.'
        exit 0
    }

    # PATH changes are process-local and restored even when configuration or compilation fails.
    $env:PATH = "$clangBin;$(Split-Path -Parent $cmake);$(Split-Path -Parent $ninja);$originalPath"
    Push-Location -LiteralPath $projectRoot
    $pushedLocation = $true
    $buildDir = Join-Path $projectRoot "build/$Preset"
    $stampPath = Join-Path $buildDir '.toolchain-environment.json'
    $environment = [ordered]@{
        projectRoot = $projectRoot
        clang = $clang
        cmake = $cmake
        ninja = $ninja
        versions = $versions
    } | ConvertTo-Json -Depth 5
    $fresh = -not (Test-Path -LiteralPath $stampPath -PathType Leaf)
    if (-not $fresh) {
        $previousEnvironment = Get-Content -LiteralPath $stampPath -Raw |
            ConvertFrom-Json | ConvertTo-Json -Depth 5
        $fresh = $previousEnvironment.Trim() -ne $environment.Trim()
    }
    $configureArgs = @('--preset', $Preset, "-DCMAKE_MAKE_PROGRAM=$($ninja.Replace('\', '/'))")
    if ($fresh) {
        Write-Host 'Configuring a fresh CMake cache for this project/toolchain environment.'
        $configureArgs += '--fresh'
    }
    Invoke-CMake $configureArgs
    $environment | Set-Content -LiteralPath $stampPath -Encoding UTF8
    $buildArgs = @('--build', '--preset', $Preset, '--parallel', "$Jobs")
    if ($Rebuild) { $buildArgs += '--clean-first' }
    Invoke-CMake $buildArgs
    Write-Host "Build succeeded: $(Join-Path $buildDir 'EI.elf')"
}
catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    exit 1
}
finally {
    if ($pushedLocation) { Pop-Location }
    $env:PATH = $originalPath
}
