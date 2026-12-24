# Build the STM-86 LITE firmware with xPack arm-none-eabi-gcc.
# Usage:
#   powershell -ExecutionPolicy Bypass -File build.ps1
#   powershell -ExecutionPolicy Bypass -File build.ps1 -ToolchainBin "C:\path\to\bin"

param(
    [string]$ToolchainBin = "",
    [ValidateSet("O2", "O3", "Os")]
    [string]$Opt = "O2"
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$src  = Join-Path $root "src"
$obj  = Join-Path $root "build\obj"
$out  = Join-Path $root "build"

if (-not $ToolchainBin) {
    if ($env:ARM_GCC_BIN) {
        $ToolchainBin = $env:ARM_GCC_BIN
    } elseif (Get-Command arm-none-eabi-gcc.exe -ErrorAction SilentlyContinue) {
        $ToolchainBin = Split-Path (Get-Command arm-none-eabi-gcc.exe).Source -Parent
    } else {
        throw "arm-none-eabi-gcc not found. Install it on PATH, pass -ToolchainBin, or set ARM_GCC_BIN."
    }
}

$gcc     = Join-Path $ToolchainBin "arm-none-eabi-gcc.exe"
$objcopy = Join-Path $ToolchainBin "arm-none-eabi-objcopy.exe"
$size    = Join-Path $ToolchainBin "arm-none-eabi-size.exe"

if (-not (Test-Path $gcc)) {
    throw "arm-none-eabi-gcc not found at $gcc"
}

$includes = @(
    "-I$src",
    "-I$src\bsp",
    "-I$src\emu",
    "-I$src\proto",
    "-I$src\third_party\fatfs"
)
$cflags = @(
    "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
    $("-" + $Opt), "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
    "-Wno-sign-compare", "-Wno-implicit-fallthrough", "-Wno-unused-variable",
    "-Wno-unused-function", "-Wno-unused-but-set-variable",
    "-ffunction-sections", "-fdata-sections", "-fno-common", "-std=gnu11",
    "-flto", "-falign-functions=16", "-falign-loops=8"
) + $includes

New-Item -ItemType Directory -Force -Path $obj | Out-Null
New-Item -ItemType Directory -Force -Path $out | Out-Null

# Force a full rebuild when compiler flags change, and rebuild any object
# older than the newest header.
$flagFile = Join-Path $obj ".cflags"
$cflagsText = ($cflags -join "`n")
$flagsChanged = $true
if (Test-Path $flagFile) {
    if ([System.IO.File]::ReadAllText($flagFile) -eq $cflagsText) {
        $flagsChanged = $false
    }
}
if ($flagsChanged) {
    Get-ChildItem -Path $obj -Filter *.o -File -ErrorAction SilentlyContinue |
        Remove-Item -Force
    [System.IO.File]::WriteAllText($flagFile, $cflagsText)
}

$newestHeader = Get-ChildItem -Path $src -Recurse -Filter *.h |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1

$sources = Get-ChildItem -Path $src -Recurse -Filter *.c | Sort-Object FullName
$objects = @()
$failed = $false

foreach ($s in $sources) {
    $rel = $s.FullName.Substring($src.Length + 1)
    $o = Join-Path $obj ($rel -replace '[\\/]', '_' -replace '\.c$', '.o')
    $objects += $o

    $needs = $true
    if (Test-Path $o) {
        $built = (Get-Item $o).LastWriteTime
        if ($built -ge $s.LastWriteTime -and
            ($null -eq $newestHeader -or $built -ge $newestHeader.LastWriteTime)) {
            $needs = $false
        }
    }
    if ($needs) {
        Write-Host "CC  $rel"
        $fileFlags = $cflags
        # The hottest translation units: the interpreter, the paged memory
        # accessors and the video renderer.
        if ($rel -match 'stm86_cpu|stm86_mem|emu_video') { $fileFlags = $cflags + "-O3" }
        & $gcc @fileFlags -c $s.FullName -o $o
        if ($LASTEXITCODE -ne 0) { $failed = $true; break }
    }
}

if ($failed) { throw "compile failed" }

$elf = Join-Path $out "stm86_lite.elf"
$ldflags = @(
    "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
    "-flto", "-O2",
    "-T", (Join-Path $root "linker\STM32F429ZGTx_LITE.ld"),
    "-nostartfiles", "-Wl,--gc-sections",
    "-Wl,-Map=$(Join-Path $out 'firmware.map')",
    "--specs=nano.specs", "--specs=nosys.specs", "-lc", "-lnosys", "-lm",
    "-Wl,--print-memory-usage"
)
Write-Host "LD  stm86_lite.elf"
& $gcc @objects @ldflags -o $elf
if ($LASTEXITCODE -ne 0) { throw "link failed" }

& $size $elf
& $objcopy -O binary $elf (Join-Path $out "stm86_lite.bin")
& $objcopy -O ihex   $elf (Join-Path $out "stm86_lite.hex")
Write-Host "Output: $elf"
