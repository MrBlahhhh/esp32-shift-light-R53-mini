# Stage a build for the web flasher: build each board's env from its committed
# source, check the images, copy them into the Pages site and add the build to
# releases.json. Two boards, two repos: the shift light's carrier board from
# esp32-shift-light-twins, the one firmware every car's board runs since
# protocol v3 (its env c3-r53 starts a fresh board as the R53; builds 1 and 2
# came from this repo's own src/), and the K-line + CAN bridge (rev C, XIAO
# ESP32-S3) from R53_Mini_Kline_Canbus_Logger_Shiftlight, found at -BridgeRepo.
#
# What it writes into -Site (the gh-pages worktree, see README.md):
#
#   index.html, flasher.js, style.css      the page, copied from here
#   releases.json                          every published build, newest first
#   firmware/<build>/<env>/...             the images for that build
#
# The page links each build to the commit it came from, so unless -Bench is
# given this refuses to publish with uncommitted changes in anything that goes
# into the firmware, and it runs the build itself rather than trusting
# whatever is lying in .pio.
#
#   .\publish-release.ps1 -Notes "Silent app handshake"      next build number, both boards
#   .\publish-release.ps1 -Build 3 -Notes "..."              replace build 3
#   .\publish-release.ps1 -Bench -Site C:\tmp\flasher        stage a bench test from the working tree
#   .\publish-release.ps1 -Envs esp32-c3                     only this board
#   .\publish-release.ps1 -Envs xiao_esp32s3                 only the bridge
#   .\publish-release.ps1 -Envs esp32-c3 -SkipBuild         use the image VS Code just built

param(
    [string]$Site = "C:\Projects\esp32-shift-light-R53-mini-pages",
    # The S3-Zero prototype was retired on 2026-09-29; build 1 is its last.
    [string[]]$Envs = @("esp32-c3", "xiao_esp32s3"),
    [string]$BridgeRepo = "C:\Projects\R53_Mini_Kline_Canbus_Logger_Shiftlight",
    [string]$ShiftLightRepo = "C:\Projects\esp32-shift-light-twins",
    [int]$Build = 0,
    [string]$Notes = "",
    [switch]$Bench,
    # PlatformIO doesn't run from every shell (Git Bash can't fetch its
    # toolchain), so the image can come from VS Code instead. It has to be
    # newer than the last commit that changed the firmware, or it isn't that source.
    [switch]$SkipBuild,
    # The release key for Bluetooth updates (web-flasher/ota-sign.ps1 in
    # esp32-shift-light-twins). Never in a repository.
    [string]$SigningKey = "C:\Projects\keys\shiftlight-ota-signing.pem"
)

$ErrorActionPreference = "Stop"
$Repo = Split-Path $PSScriptRoot -Parent
# The signing lives with the firmware, which is the one that checks it.
. (Join-Path $ShiftLightRepo "web-flasher\ota-sign.ps1")
$SourceRepoUrl = "https://github.com/MrBlahhhh/esp32-shift-light-R53-mini"

# Each board: the PlatformIO project it builds from, the chip id in its image
# header (byte 12; the page picks the folder by chip, and this makes sure the
# folder holds that chip's image), the app's file name, and the repo its source
# link points at, when that repo is public. The bridge's is private, so the page
# gets its commit and no link. The bridge also reports its own firmware number,
# which is how a board on the car is identified, from CAPS_FIRMWARE_BUILD.
$Targets = [ordered]@{
    "esp32-c3" = @{
        # Private, so the page shows the commit and no link.
        Dir = $ShiftLightRepo; PioEnv = "c3-r53"; ChipId = 5; Prefix = "shiftlight"
        RepoUrl = "https://github.com/MrBlahhhh/esp32-shift-light-twins"; Public = $false; Ota = $true
    }
    # The same board with an S3 SuperMini, hosting the dash screen on its USB-C. Signed like the
    # C3's; the phone app only offers Bluetooth updates for chips it maps to a board key.
    "s3mini-r53" = @{
        Dir = $ShiftLightRepo; PioEnv = "s3mini-r53"; ChipId = 9; Prefix = "shiftlight"
        RepoUrl = "https://github.com/MrBlahhhh/esp32-shift-light-twins"; Public = $false; Ota = $true
    }
    "xiao_esp32s3" = @{
        Dir = (Join-Path $BridgeRepo "firmware\esp32_shiftlight_wideband"); PioEnv = "xiao_esp32s3"; ChipId = 9; Prefix = "bridge"
        RepoUrl = "https://github.com/MrBlahhhh/R53_Mini_Kline_Canbus_Logger_Shiftlight"; Public = $false
        BuildFile = "src\main.cpp"; BuildPattern = '#define CAPS_FIRMWARE_BUILD\s+(\d+)'
    }
}
foreach ($envName in $Envs) {
    if (-not $Targets.Contains($envName)) { throw "no target for $envName; add it to `$Targets" }
}

# Run git and return its stdout. Continue, not Stop: Windows PowerShell turns
# any stderr line from a native program into a terminating error.
function Run-Git([string]$Dir) {
    $ErrorActionPreference = "Continue"
    $out = & git.exe -C $Dir @args 2>$null
    return @{ Out = $out; Ok = ($LASTEXITCODE -eq 0) }
}

function Hex([uint32]$n) { return "0x" + $n.ToString("x") }

function Hash([string]$path, [string]$algorithm) {
    return (Get-FileHash -Algorithm $algorithm -LiteralPath $path).Hash.ToLower()
}

# partitions.bin is 32-byte records: AA 50, type, subtype, offset, size,
# 16-byte label, flags. It ends at an EB EB md5 record or at erased flash.
function Read-PartitionTable([string]$path) {
    $bytes = [System.IO.File]::ReadAllBytes($path)
    $parts = [ordered]@{}
    for ($i = 0; $i + 32 -le $bytes.Length; $i += 32) {
        if ($bytes[$i] -ne 0xAA -or $bytes[$i + 1] -ne 0x50) { break }
        $label = [System.Text.Encoding]::ASCII.GetString($bytes, $i + 12, 16).TrimEnd([char]0)
        $parts[$label] = [pscustomobject]@{
            Offset = [BitConverter]::ToUInt32($bytes, $i + 4)
            Size = [BitConverter]::ToUInt32($bytes, $i + 8)
        }
    }
    return $parts
}

function Check-Image([string]$path, [int]$chipId) {
    $bytes = [System.IO.File]::ReadAllBytes($path)
    if ($bytes[0] -ne 0xE9) { throw "$path is not an ESP image (first byte $(Hex $bytes[0]))" }
    if ($bytes[12] -ne $chipId) { throw "$path is built for chip id $($bytes[12]), expected $chipId" }
}

# ---------------------------------------------------------------- source

# Per board, since the two come from different repos.
$commits = @{}
foreach ($envName in $Envs) {
    $dir = $Targets[$envName].Dir
    $dirty = Run-Git $dir status --porcelain -- src include lib platformio.ini
    if ($dirty.Out) {
        Write-Host "Uncommitted changes that go into the $envName firmware:"
        $dirty.Out | ForEach-Object { Write-Host "  $_" }
        if (-not $Bench) { throw "commit them first, or use -Bench for a local test" }
    }
    if (-not $Bench) {
        $commit = "$((Run-Git $dir rev-parse HEAD).Out)".Trim()
        $pushed = Run-Git $dir branch -r --contains $commit
        if (-not $pushed.Out) { Write-Host "WARNING: $envName $($commit.Substring(0, 7)) is not on any remote branch yet. Push it before the page goes live, or its source link is a 404." }
        $commits[$envName] = $commit
    }
}
# The release-level link is the shift light's, as in builds before the bridge.
$sourceCommit = $commits["esp32-c3"]

# ---------------------------------------------------------------- build

$pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
if (-not (Test-Path $pio)) { $pio = "pio" }
foreach ($envName in $Envs) {
    if ($SkipBuild) {
        $app = Join-Path $Targets[$envName].Dir ".pio\build\$($Targets[$envName].PioEnv)\firmware.bin"
        if (-not (Test-Path $app)) { throw "$app is missing; build $($Targets[$envName].PioEnv) in VS Code first" }
        $built = (Get-Item $app).LastWriteTime
        $committed = [DateTimeOffset]::FromUnixTimeSeconds([int64]"$((Run-Git $Targets[$envName].Dir log -1 --format=%ct -- src include lib platformio.ini).Out)".Trim()).LocalDateTime
        if (-not $Bench -and $built -lt $committed) {
            throw "$app was built at $built, before HEAD was committed at $committed; build it again"
        }
        Write-Host "Using $envName as built at $built"
        continue
    }
    Write-Host "Building $envName"
    $ErrorActionPreference = "Continue"
    & $pio run -d $Targets[$envName].Dir -e $Targets[$envName].PioEnv
    $built = $LASTEXITCODE -eq 0
    $ErrorActionPreference = "Stop"
    if (-not $built) { throw "pio run failed for $envName" }
}

# The same file `pio run -t upload` writes at 0xe000: otadata with ota_seq 1,
# which boots app0.
$bootApp0 = Join-Path $env:USERPROFILE ".platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin"
$bootApp0Bytes = [System.IO.File]::ReadAllBytes($bootApp0)
if ($bootApp0Bytes.Length -ne 0x2000 -or [BitConverter]::ToUInt32($bootApp0Bytes, 0) -ne 1) {
    throw "$bootApp0 is not the 8 KB otadata with ota_seq 1 this script expects"
}

# ---------------------------------------------------------------- build number

$manifestPath = Join-Path $Site "releases.json"
$others = @()
if (Test-Path $manifestPath) {
    $others = @((Get-Content $manifestPath -Raw | ConvertFrom-Json).releases)
}
if ($Build -le 0) {
    $Build = 1 + (@($others | ForEach-Object { [int]$_.build }) + 0 | Measure-Object -Maximum).Maximum
}
$others = @($others | Where-Object { [int]$_.build -ne $Build })
Write-Host "Build $Build$(if ($Bench) { ' (bench)' } else { " from $(($commits.Values | ForEach-Object { $_.Substring(0, 7) }) -join ', ')" })"

# ---------------------------------------------------------------- stage each board

$boardEntries = [ordered]@{}

foreach ($envName in $Envs) {
    Write-Host "== $envName"
    $target = $Targets[$envName]
    $dir = Join-Path $target.Dir ".pio\build\$($target.PioEnv)"
    $bootloader = Join-Path $dir "bootloader.bin"
    $table = Join-Path $dir "partitions.bin"
    $app = Join-Path $dir "firmware.bin"
    foreach ($path in @($bootloader, $table, $app)) {
        if (-not (Test-Path $path)) { throw "$path is missing; did the build run?" }
    }
    Check-Image $bootloader $target.ChipId
    Check-Image $app $target.ChipId

    $parts = Read-PartitionTable $table
    foreach ($name in @("nvs", "otadata", "app0")) {
        if (-not $parts.Contains($name)) { throw "$envName partition table has no $name" }
    }
    # The page writes an update at these two addresses and never the rest; a
    # table that moved them is a different layout and needs a fresh install.
    if ($parts["app0"].Offset -ne 0x10000 -or $parts["otadata"].Offset -ne 0xe000) {
        throw "$envName has app0 at $(Hex $parts['app0'].Offset) and otadata at $(Hex $parts['otadata'].Offset), expected 0x10000 and 0xe000"
    }
    $appSize = (Get-Item $app).Length
    if ($appSize -gt $parts["app0"].Size) { throw "$envName firmware.bin is $appSize bytes, app0 holds $($parts['app0'].Size)" }

    $outDir = Join-Path $Site "firmware\$Build\$envName"
    if (Test-Path $outDir) { Remove-Item -Recurse -Force $outDir }
    New-Item -ItemType Directory -Force $outDir | Out-Null
    # The app gets the build in its name so a downloaded copy says what it is.
    $appName = "$($target.Prefix)-$envName-build$Build.bin"
    Copy-Item $bootloader -Destination (Join-Path $outDir "bootloader.bin")
    Copy-Item $table -Destination (Join-Path $outDir "partitions.bin")
    Copy-Item $bootApp0 -Destination (Join-Path $outDir "boot_app0.bin")
    Copy-Item $app -Destination (Join-Path $outDir $appName)

    function File-Entry([string]$name, [uint32]$offset, [string]$what) {
        $path = Join-Path $outDir $name
        return [ordered]@{
            what = $what
            path = "firmware/$Build/$envName/$name"
            offset = Hex $offset
            size = (Get-Item $path).Length
            md5 = Hash $path MD5
            sha256 = Hash $path SHA256
        }
    }

    # Update writes otadata as well as the app. A board updated over Bluetooth
    # boots app1, and writing app0 alone would change nothing it runs.
    # Otadata goes after the app: if the write stops in between, otadata still
    # names whatever the board booted before. NVS at 0x9000, where the saved
    # config lives, is never written.
    $update = @(
        (File-Entry $appName 0x10000 "app"),
        (File-Entry "boot_app0.bin" 0xe000 "otadata")
    )
    # The C3 and S3 load the second-stage bootloader from 0x0 (the original
    # ESP32 used 0x1000; this firmware doesn't build for it).
    $fresh = @(
        (File-Entry "bootloader.bin" 0x0 "bootloader"),
        (File-Entry "partitions.bin" 0x8000 "partitions"),
        (File-Entry "boot_app0.bin" 0xe000 "otadata"),
        (File-Entry $appName 0x10000 "app")
    )

    # What the phone app sends over Bluetooth: the same app image, with the
    # release key's signature. A bench build without the key still flashes over
    # USB; it just can't be installed from the app.
    $ota = $null
    if ($target.Ota) {
        if ($Bench -and -not (Test-Path $SigningKey)) {
            Write-Host "  no signing key, so no Bluetooth update for this bench build"
        } else {
            $ota = Get-OtaEntry (Join-Path $outDir $appName) "firmware/$Build/$envName/$appName" $SigningKey $target.Dir
            Write-Host "  signed for Bluetooth updates, image $($ota.imageDigest.Substring(0, 12))"
        }
    }

    $partMap = [ordered]@{}
    foreach ($name in $parts.Keys) { $partMap[$name] = Hex $parts[$name].Offset }

    $firmwareBuild = $null
    if ($target.BuildFile) {
        $match = Select-String -Path (Join-Path $target.Dir $target.BuildFile) -Pattern $target.BuildPattern
        if (-not $match) { throw "no firmware build number in $($target.BuildFile)" }
        $firmwareBuild = [int]$match.Matches[0].Groups[1].Value
        Write-Host "  firmware build $firmwareBuild"
    }

    $boardEntries[$envName] = [ordered]@{
        sourceRepo = $(if ($target.Public) { $target.RepoUrl } else { $null })
        sourceCommit = $commits[$envName]
        firmwareBuild = $firmwareBuild
        partitionTable = [ordered]@{ offset = "0x8000"; size = (Get-Item $table).Length; md5 = Hash $table MD5 }
        partitions = $partMap
        update = $update
        fresh = $fresh
        ota = $ota
    }
    Write-Host "  app $appSize bytes of $($parts['app0'].Size)"
    Write-Host "  update: $(($update | ForEach-Object { "$($_.offset) $($_.what)" }) -join ', ')"
    Write-Host "  fresh:  erase, $(($fresh | ForEach-Object { "$($_.offset) $($_.what)" }) -join ', ')"
}

# ---------------------------------------------------------------- releases.json

$release = [ordered]@{
    build = $Build
    date = (Get-Date).ToString("yyyy-MM-dd")
    bench = [bool]$Bench
    notes = $Notes
    sourceCommit = $sourceCommit
    boards = $boardEntries
}

$releases = @(@($release) + $others | Sort-Object -Property { [int]$_.build } -Descending)
$manifest = [ordered]@{ schema = 1; sourceRepo = $SourceRepoUrl; releases = $releases }
$json = ConvertTo-Json -InputObject $manifest -Depth 12
[System.IO.File]::WriteAllText($manifestPath, $json, (New-Object System.Text.UTF8Encoding $false))

foreach ($page in @("index.html", "flasher.js", "style.css")) {
    Copy-Item (Join-Path $PSScriptRoot $page) -Destination $Site -Force
}
# Serve the files as they are; Pages would otherwise run them through Jekyll.
$noJekyll = Join-Path $Site ".nojekyll"
if (-not (Test-Path $noJekyll)) { New-Item -ItemType File $noJekyll | Out-Null }

Write-Host ""
Write-Host "Staged build $Build in $Site."
Write-Host "Try it locally:  cd $Site; python -m http.server 8000   then open http://localhost:8000 in Chrome or Edge"
if (-not $Bench) {
    Write-Host "Then commit and push the site (see README.md)."
}
