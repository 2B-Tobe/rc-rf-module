# build.ps1 - builds rc_module_trx from a PowerShell prompt (Windows).
#
#   .\build.ps1        run it in the project folder, or give its full path
#
# One build fits every board: the firmware looks for the display and for the 459 MHz radio at power-up, and takes
# MULTI or PPM, whichever arrives. There is one build setting, in module_config.h: MODULE_TOOLS (0 = the flying
# modes only, 1 = with the capture tools, the TX test and the 459 MHz-only modes). The build prints it.
# The board (the module, or a Seeed XIAO MG24) is in board_config.h.
#
# What it does:
#   1. Marks app_process.c as changed. The protocol files (rlink.c, nrf24_rx.c,
#      frsky_d8.c, frsky_d16.c, dsm_tx.c, dsm_rx.c, dsm_cap.c, sbus_out.c,
#      rx_store.c, bay_serial.c and etx_multi.c) are #included into app_process.c, so without this the build
#      would not notice that one of them changed.
#   2. Finds CMake: first the copy installed by Simplicity Studio or the Silicon
#      Labs VS Code extension (%USERPROFILE%\.silabs\slt\installs\conan\p\...),
#      otherwise a CMake on PATH (3.25 or newer). Nothing is tied to one PC or
#      one user name.
#   3. Copies the RAIL radio library in from the installed Simplicity SDK if
#      it is missing (it is not in the repository, see CREDITS.md), and keeps
#      the SDK's iostream_printf.c (Silicon Labs MSLA) out of the build: the
#      project's own log_putchar.c does that job.
#   4. Configures and builds cmake_gcc\. The compiler and Ninja are located by
#      cmake_gcc\toolchain.cmake, which the IDE generates when the project is
#      imported.
#
# Result: cmake_gcc\build\base\rc_module_trx.hex
# Flash:  pyocd flash -t efr32mg24a420f1536im48 cmake_gcc\build\base\rc_module_trx.hex   (from the VS Code terminal)

$ErrorActionPreference = 'Stop'
$proj  = $PSScriptRoot

# the one setting in module_config.h, shown so the build says what it is
$line = Get-Content (Join-Path $proj 'module_config.h') | Where-Object { $_ -match '^#define MODULE_TOOLS\s+(\S+)' } | Select-Object -First 1
if (-not $line) { throw "module_config.h: no line '#define MODULE_TOOLS ...' found." }
[void]($line -match '^#define MODULE_TOOLS\s+(\S+)'); $tools = $Matches[1]
if ($tools -ne '0' -and $tools -ne '1') { throw "module_config.h: MODULE_TOOLS is '$tools'; it must be 0 or 1." }
Write-Host 'Build: AUTO - one firmware for every board (display, 459 MHz radio and input are found at power-up)'
Write-Host ('Tools: ' + $(if ($tools -eq '1') { 'IN - capture modes, TX test, 459 MHz-only modes' } else { 'OUT - the flying modes only' }))
# the board in board_config.h, shown so the build says what it is for
$board = (Get-Content (Join-Path $proj 'board_config.h') | Where-Object { $_ -match '^#define BOARD\s+BOARD_' } | Select-Object -First 1)
$xiao  = ($board -match 'BOARD_XIAO_MG24')
Write-Host ('Board: ' + $(if ($xiao) { 'Seeed XIAO MG24 (do NOT flash this build onto the module)' } else { 'RF-BM-MG24 module (the normal build)' }))
$conan = Join-Path $env:USERPROFILE '.silabs\slt\installs\conan\p'

if (-not (Test-Path (Join-Path $proj 'cmake_gcc\CMakePresets.json'))) {
  throw "cmake_gcc\ is missing. Import rc_module_trx.slcp once in Simplicity Studio or VS Code (Silicon Labs extension); that generates cmake_gcc\. Then run build.ps1 again."
}

# 0. No Silicon Labs MSLA source in the build. The SDK's iostream_printf.c is replaced by the project's own
# log_putchar.c. If the project was generated again from rc_module_trx.slcp, the generated list names the SDK file
# again: take it out here, and remove the two files if the import copied them in.
$cm  = Join-Path $proj 'cmake_gcc\rc_module_trx.cmake'
$txt = [System.IO.File]::ReadAllText($cm)
if ($txt -match 'iostream_printf\.c' -or $txt -notmatch 'log_putchar\.c') {
  $txt = $txt -replace '(?m)^[^\n]*printf/src/iostream_printf\.c"\r?\n', ''
  $txt = $txt -replace '(?m)^[^\n]*COPIED_SDK_PATH\}/printf/inc"\r?\n', ''
  if ($txt -notmatch 'log_putchar\.c') {
    $txt = $txt -replace '(?m)^(\s*)"\.\./app_process\.c"', ('$1"../app_process.c"' + "`n" + '$1"../log_putchar.c"')
  }
  [System.IO.File]::WriteAllText($cm, $txt, (New-Object System.Text.UTF8Encoding($false)))
  Write-Host 'Project list was generated again: iostream_printf.c (MSLA) taken out of the build, log_putchar.c put in.'
}
foreach ($f in 'printf\src\iostream_printf.c', 'printf\inc\iostream_printf.h') {
  Remove-Item (Join-Path $proj (Join-Path 'simplicity_sdk_2026.6.1' $f)) -ErrorAction SilentlyContinue
}

# 1. force the rebuild of app_process.c and everything #included into it
(Get-Item (Join-Path $proj 'app_process.c')).LastWriteTime = Get-Date

# 2. CMake: the Silicon Labs copy first, then PATH
$cmake = $null
if (Test-Path $conan) {
  $cmake = Get-ChildItem -Path (Join-Path $conan '*\p\bin\cmake.exe') -ErrorAction SilentlyContinue |
           Sort-Object LastWriteTime -Descending | Select-Object -First 1 -ExpandProperty FullName
}
if (-not $cmake) {
  $c = Get-Command cmake -ErrorAction SilentlyContinue
  if ($c) { $cmake = $c.Source }
}
if (-not $cmake) {
  throw "CMake not found. Install Simplicity Studio 6 or VS Code with the Silicon Labs extension (Simplicity SDK 2026.6.1, Arm GCC 14.2), import rc_module_trx.slcp, then run build.ps1 again."
}

# the Silicon Labs Ninja and Arm GCC go on PATH too, as the IDE does it
$dirs = @(Split-Path $cmake)
if (Test-Path $conan) {
  Get-ChildItem -Path (Join-Path $conan '*\p\ninja.exe'), (Join-Path $conan '*\p\bin\arm-none-eabi-gcc.exe') -ErrorAction SilentlyContinue |
    ForEach-Object { $dirs += $_.DirectoryName }
}
$env:Path = (($dirs | Select-Object -Unique) -join ';') + ';' + $env:Path
Write-Host "CMake: $cmake"

# 3. The Silicon Labs RAIL radio library (a binary, Zlib) is not in this repository. Importing the project
# normally copies it in; if it is missing it is taken from the installed SDK (only the 2026.6.1 copy, checked by
# its SHA-256).
$sdkfiles = @(
  @{ Path = 'rail_library\autogen\librail_release\librail_efr32xg24_gcc_release.a'; Text = $false;
     Hash = 'DA19EB0EE0E947C7301EA08A697065ABC84CB6E663B8CC6852ED03934CF801B6' }
)
function Get-SdkHash($file, $text) {
  $bytes = [System.IO.File]::ReadAllBytes($file)
  if ($text) { $bytes = [byte[]]($bytes | Where-Object { $_ -ne 13 }) }
  $sha = [System.Security.Cryptography.SHA256]::Create()
  return ([System.BitConverter]::ToString($sha.ComputeHash($bytes)) -replace '-', '')
}
$roots = @($conan, (Join-Path $env:USERPROFILE 'SimplicityStudio'), 'C:\SiliconLabs') | Where-Object { Test-Path $_ }
foreach ($f in $sdkfiles) {
  $dest = Join-Path $proj (Join-Path 'simplicity_sdk_2026.6.1' $f.Path)
  if (Test-Path $dest) { continue }
  $name  = Split-Path $f.Path -Leaf
  $found = $roots | ForEach-Object { Get-ChildItem -Path $_ -Recurse -Filter $name -ErrorAction SilentlyContinue } |
           Where-Object { (Get-SdkHash $_.FullName $f.Text) -eq $f.Hash } | Select-Object -First 1
  if (-not $found) {
    throw "$name not found. Install the Simplicity SDK 2026.6.1 (Simplicity Studio 6 or the Silicon Labs VS Code extension) and import rc_module_trx.slcp, then run build.ps1 again."
  }
  New-Item -ItemType Directory -Force -Path (Split-Path $dest) | Out-Null
  Copy-Item $found.FullName $dest
  Write-Host "Copied from the installed SDK: $($found.FullName)"
}

# 4. configure and build
Push-Location (Join-Path $proj 'cmake_gcc')
try {
  & $cmake --preset project
  if ($LASTEXITCODE -ne 0) { throw "CMake configure failed (see above)." }
  & $cmake --build --preset default_config
  if ($LASTEXITCODE -ne 0) { throw "Build failed (see above)." }
} finally {
  Pop-Location
}
Write-Host ("Built: " + (Join-Path $proj 'cmake_gcc\build\base\rc_module_trx.hex'))
if ($xiao) { Write-Host 'This is a XIAO MG24 build: flash it onto a XIAO only (docs/XIAO_MG24.md). Set BOARD back to BOARD_MODULE in board_config.h before building for the module.' }
