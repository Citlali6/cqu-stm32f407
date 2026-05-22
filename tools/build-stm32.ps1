param(
    [Parameter(Mandatory = $true)]
    [string]$Project,

    [string]$Config = "Debug",

    [switch]$Full,

    [string]$Target = "main-build",

    [string]$CubeIDE,

    [string]$MakePath,

    [string]$GccBin
)

$ErrorActionPreference = "Stop"

function Resolve-ExistingPath {
    param([string]$Path)

    $resolved = Resolve-Path -LiteralPath $Path -ErrorAction Stop
    return $resolved.ProviderPath
}

function Get-PluginRoots {
    param([string]$CubeIDEPath)

    $roots = @()

    if ($CubeIDEPath) {
        $idePath = Resolve-ExistingPath $CubeIDEPath
        $directPlugins = Join-Path $idePath "plugins"
        $nestedPlugins = Join-Path $idePath "STM32CubeIDE\plugins"

        if (Test-Path -LiteralPath $directPlugins) {
            $roots += $directPlugins
        }
        if (Test-Path -LiteralPath $nestedPlugins) {
            $roots += $nestedPlugins
        }
    } else {
        $basePaths = @(
            "D:\ST",
            "C:\ST",
            "C:\Program Files\STMicroelectronics",
            "C:\Program Files (x86)\STMicroelectronics"
        )

        foreach ($basePath in $basePaths) {
            if (!(Test-Path -LiteralPath $basePath)) {
                continue
            }

            $cubeDirs = Get-ChildItem -LiteralPath $basePath -Directory -Filter "STM32CubeIDE*" -ErrorAction SilentlyContinue
            foreach ($cubeDir in $cubeDirs) {
                $directPlugins = Join-Path $cubeDir.FullName "plugins"
                $nestedPlugins = Join-Path $cubeDir.FullName "STM32CubeIDE\plugins"

                if (Test-Path -LiteralPath $directPlugins) {
                    $roots += $directPlugins
                }
                if (Test-Path -LiteralPath $nestedPlugins) {
                    $roots += $nestedPlugins
                }
            }
        }
    }

    return $roots | Select-Object -Unique
}

function Find-CubeTool {
    param(
        [string[]]$PluginRoots,
        [string]$PluginFilter,
        [string]$ToolRelativePath
    )

    $candidates = @()

    foreach ($pluginRoot in $PluginRoots) {
        if (!(Test-Path -LiteralPath $pluginRoot)) {
            continue
        }

        $plugins = Get-ChildItem -LiteralPath $pluginRoot -Directory -Filter $PluginFilter -ErrorAction SilentlyContinue
        foreach ($plugin in $plugins) {
            $toolPath = Join-Path $plugin.FullName $ToolRelativePath
            if (Test-Path -LiteralPath $toolPath) {
                $candidates += Get-Item -LiteralPath $toolPath
            }
        }
    }

    if ($candidates.Count -eq 0) {
        return $null
    }

    return ($candidates | Sort-Object FullName -Descending | Select-Object -First 1).FullName
}

$projectPath = Resolve-ExistingPath $Project
$buildDir = Join-Path $projectPath $Config

if (!(Test-Path -LiteralPath $buildDir)) {
    throw "Build config folder not found: $buildDir"
}

$makefileLower = Join-Path $buildDir "makefile"
$makefileUpper = Join-Path $buildDir "Makefile"
if (!(Test-Path -LiteralPath $makefileLower) -and !(Test-Path -LiteralPath $makefileUpper)) {
    throw "Makefile not found in: $buildDir"
}

$pluginRoots = Get-PluginRoots $CubeIDE

if (!$MakePath) {
    $MakePath = Find-CubeTool `
        -PluginRoots $pluginRoots `
        -PluginFilter "com.st.stm32cube.ide.mcu.externaltools.make.win32_*" `
        -ToolRelativePath "tools\bin\make.exe"
}

if (!$MakePath) {
    throw "STM32CubeIDE make.exe was not found. Pass -CubeIDE or -MakePath explicitly."
}

$MakePath = Resolve-ExistingPath $MakePath
$makeBin = Split-Path -Parent $MakePath

if (!$GccBin) {
    $gccExe = Find-CubeTool `
        -PluginRoots $pluginRoots `
        -PluginFilter "com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*.win32_*" `
        -ToolRelativePath "tools\bin\arm-none-eabi-gcc.exe"

    if ($gccExe) {
        $GccBin = Split-Path -Parent $gccExe
    }
}

if (!$GccBin) {
    throw "STM32CubeIDE ARM GCC was not found. Pass -CubeIDE or -GccBin explicitly."
}

$GccBin = Resolve-ExistingPath $GccBin
$gccExePath = Join-Path $GccBin "arm-none-eabi-gcc.exe"
if (!(Test-Path -LiteralPath $gccExePath)) {
    throw "arm-none-eabi-gcc.exe not found in: $GccBin"
}

$tmpDir = Join-Path $buildDir ".tmp"
New-Item -ItemType Directory -Force -Path $tmpDir | Out-Null

$env:TEMP = $tmpDir
$env:TMP = $tmpDir
$env:PATH = "$makeBin;$GccBin;$env:PATH"

$makeArgs = @("-C", $buildDir)
if ($Full) {
    $makeArgs += "-B"
}
$makeArgs += $Target

Write-Host "Project: $projectPath"
Write-Host "Config : $Config"
Write-Host "Make   : $MakePath"
Write-Host "GCC    : $GccBin"
Write-Host "Temp   : $tmpDir"
Write-Host "Target : $Target"
if ($Full) {
    Write-Host "Mode   : full rebuild"
} else {
    Write-Host "Mode   : incremental build"
}
Write-Host ""

& $MakePath @makeArgs
exit $LASTEXITCODE
