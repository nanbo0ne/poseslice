[CmdletBinding()]
param(
    [string] $EngineRoot,
    [string] $OutputDirectory,
    [switch] $Check
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$projectFile = Join-Path $PSScriptRoot 'AnatomyViewer.uproject'
$prepareScript = Join-Path $PSScriptRoot 'tools\prepare_unreal.py'
$dataRoot = Join-Path $PSScriptRoot 'AnatomyData'
$launcherSource = Join-Path $PSScriptRoot 'tools\LaunchAnatomyViewer.cs'
$launcherCompiler = Join-Path $env:SystemRoot 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'

function Get-UEInstallCandidates {
    if ($EngineRoot) {
        $EngineRoot
        return
    }
    if ($env:ANATOMY_UE_ENGINE_ROOT) {
        $env:ANATOMY_UE_ENGINE_ROOT
    }
    foreach ($registry in @(
        'HKLM:\SOFTWARE\EpicGames\Unreal Engine\5.8',
        'HKLM:\SOFTWARE\WOW6432Node\EpicGames\Unreal Engine\5.8'
    )) {
        $entry = Get-ItemProperty -LiteralPath $registry -Name InstalledDirectory -ErrorAction SilentlyContinue
        if ($entry -and $entry.InstalledDirectory) {
            $entry.InstalledDirectory
        }
    }
    $registry = 'HKCU:\SOFTWARE\Epic Games\Unreal Engine\Builds'
    $customBuilds = Get-ItemProperty -LiteralPath $registry -ErrorAction SilentlyContinue
    if ($customBuilds) {
        foreach ($entry in $customBuilds.PSObject.Properties) {
            if ($entry.Name -notlike 'PS*' -and $entry.Value -is [string]) {
                $entry.Value
            }
        }
    }
    $manifestDir = Join-Path $env:ProgramData 'Epic\EpicGamesLauncher\Data\Manifests'
    foreach ($file in (Get-ChildItem -LiteralPath $manifestDir -Filter '*.item' -File -ErrorAction SilentlyContinue)) {
        try {
            $installation = ConvertFrom-Json -InputObject (Get-Content -Raw -Encoding UTF8 -LiteralPath $file.FullName)
            if ($installation.PSObject.Properties['AppName'] -and $installation.AppName -eq 'UE_5.8' -and
                $installation.PSObject.Properties['InstallLocation']) {
                $installation.InstallLocation
            }
        } catch {
            Write-Verbose "Skipped unreadable Epic manifest: $($file.FullName)"
        }
    }
    Join-Path $env:ProgramFiles 'Epic Games\UE_5.8'
    foreach ($drive in @('D:\', 'E:\')) {
        foreach ($relative in @('UE_5.8', 'UnrealEngine\UE_5.8', 'Unreal\UE_5.8', 'Epic Games\UE_5.8', 'Program Files\Epic Games\UE_5.8')) {
            Join-Path $drive $relative
        }
    }
}

function Find-Unreal58 {
    foreach ($candidate in (Get-UEInstallCandidates | Select-Object -Unique)) {
        $candidate = [Environment]::ExpandEnvironmentVariables($candidate)
        if (-not (Test-Path -LiteralPath $candidate -PathType Container)) {
            continue
        }
        $location = (Resolve-Path -LiteralPath $candidate).Path
        $versionPath = Join-Path $location 'Engine\Build\Build.version'
        if (-not (Test-Path -LiteralPath $versionPath -PathType Leaf)) {
            continue
        }
        $version = ConvertFrom-Json -InputObject (Get-Content -Raw -Encoding UTF8 -LiteralPath $versionPath)
        if ($version.MajorVersion -ne 5 -or $version.MinorVersion -ne 8) {
            Write-Verbose "Skipping Unreal $($version.MajorVersion).$($version.MinorVersion) at $location"
            continue
        }
        $files = [ordered]@{
            Root = $location
            Version = "5.8.$($version.PatchVersion)"
            Build = (Join-Path $location 'Engine\Build\BatchFiles\Build.bat')
            Uat = (Join-Path $location 'Engine\Build\BatchFiles\RunUAT.bat')
            Editor = (Join-Path $location 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe')
        }
        foreach ($entry in @('Build', 'Uat', 'Editor')) {
            if (-not (Test-Path -LiteralPath $files[$entry] -PathType Leaf)) {
                Write-Verbose "Incomplete Unreal 5.8 installation. Missing $($files[$entry])"
                $files = $null
                break
            }
        }
        if ($files) {
            return [pscustomobject]$files
        }
    }
    throw 'Unreal Engine 5.8 was not found with Build.bat, RunUAT.bat, and UnrealEditor-Cmd.exe. Supply -EngineRoot with the UE 5.8 installation directory.'
}

function Resolve-DataFile([string] $Root, [string] $Relative) {
    if ([string]::IsNullOrWhiteSpace($Relative) -or [IO.Path]::IsPathRooted($Relative)) {
        throw "Invalid relative asset path: $Relative"
    }
    $path = [IO.Path]::GetFullPath((Join-Path $Root $Relative))
    $prefix = $Root.TrimEnd('\', '/') + [IO.Path]::DirectorySeparatorChar
    if (-not $path.StartsWith($prefix, [StringComparison]::OrdinalIgnoreCase) -or
        -not (Test-Path -LiteralPath $path -PathType Leaf)) {
        throw "Missing or out-of-tree asset: $path"
    }
    return $path
}

function Test-MeshFile([string] $Root, [string] $Relative) {
    $path = Resolve-DataFile $Root $Relative
    $reader = [IO.BinaryReader]::new([IO.File]::OpenRead($path))
    try {
        $magic = [Text.Encoding]::ASCII.GetString($reader.ReadBytes(4))
        $vertices = $reader.ReadUInt32()
        $triangles = $reader.ReadUInt32()
        if ($magic -ne 'ANM1' -or $vertices -eq 0 -or $triangles -eq 0 -or
            $reader.BaseStream.Length -ne (12 + 32L * $vertices + 16L * $triangles)) {
            throw "Invalid ANM1 header or length: $path"
        }
    } finally {
        $reader.Dispose()
    }
}

function Test-SourceData {
    $root = (Resolve-Path -LiteralPath $dataRoot).Path
    $body = ConvertFrom-Json -InputObject (Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $root 'anatomy.json'))
    $rooms = ConvertFrom-Json -InputObject (Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $root 'environments.json'))
    $nativeParts = @($body.parts | Where-Object { $_.kind -notin 'fill', 'marrow' })
    $approximateLayers = @($body.parts | Where-Object { $_.kind -in 'fill', 'marrow' } | ForEach-Object layer)
    $nativeLayers = @($body.layers | Where-Object { $_.id -notin $approximateLayers })
    if ($body.version -ne 1 -or $body.coordinates -ne 'blender_meters' -or
        $nativeParts.Count -ne 197 -or $nativeLayers.Count -ne 20) {
        throw 'Expected the ANM1 female model with 197 parts in 20 layers.'
    }
    $expectedRooms = @('apartment', 'gallery', 'hospital', 'studio')
    if (@($rooms.scenes).Count -ne 4 -or @($expectedRooms | Where-Object { $_ -notin $rooms.scenes.id }).Count -ne 0) {
        throw 'Expected the apartment, gallery, hospital, and studio scenes.'
    }
    foreach ($entry in @(@{ Parts = $body.parts; Materials = $body.materials },
                         @{ Parts = @($rooms.scenes | ForEach-Object { $_.parts }); Materials = $rooms.materials })) {
        $ids = $entry.Materials.PSObject.Properties.Name
        foreach ($part in $entry.Parts) {
            if (-not $part.materials -or @($part.materials | Where-Object { $_ -notin $ids }).Count -gt 0) {
                throw "Missing material for part $($part.id)"
            }
            Test-MeshFile $root $part.file
            if ($part.PSObject.Properties['volume_file']) {
                Test-MeshFile $root $part.volume_file
            }
        }
        foreach ($material in $entry.Materials.PSObject.Properties.Value) {
            foreach ($type in @('color', 'normal', 'opacity', 'roughness_map', 'metallic_map', 'bump', 'specular')) {
                if ($material.PSObject.Properties[$type] -and $material.$type) {
                    $null = Resolve-DataFile $root $material.$type
                }
            }
        }
    }
    foreach ($scene in $rooms.scenes) {
        $null = Resolve-DataFile $root $scene.fbx
    }
    Write-Host "Assets: $(@($body.parts).Count) anatomy parts, $(@($body.layers).Count) layers, and four environments passed preflight."
}

function Invoke-Batch([string] $Executable, [string[]] $Arguments, [string] $Stage) {
    Write-Host $Stage
    & $Executable @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$Stage failed with exit code $LASTEXITCODE."
    }
}

foreach ($source in @($projectFile, $prepareScript, $launcherSource)) {
    if (-not (Test-Path -LiteralPath $source -PathType Leaf)) {
        throw "Missing project input: $source"
    }
}
Test-SourceData
$engine = Find-Unreal58
Write-Host "Engine: $($engine.Version) at $($engine.Root)"
$tar = Get-Command tar.exe -CommandType Application -ErrorAction Stop
if (-not (Test-Path -LiteralPath $launcherCompiler -PathType Leaf)) {
    throw "The Windows .NET Framework x64 C# compiler is required for the Chinese-named launcher: $launcherCompiler"
}
if ($Check) {
    Write-Host 'Preflight passed. No files have been changed.'
    return
}

if (-not $OutputDirectory) {
    $OutputDirectory = Join-Path $PSScriptRoot 'Dist'
}
$outputBase = [IO.Path]::GetFullPath($OutputDirectory)
$runFolder = Join-Path $outputBase ('Win64-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
if (Test-Path -LiteralPath $runFolder) {
    throw "Build output already exists: $runFolder"
}
$null = New-Item -Path $runFolder -ItemType Directory -Force
$archive = Join-Path $runFolder 'Archive'
$editorLog = Join-Path $runFolder 'Prepare-Unreal.log'
Invoke-Batch $engine.Build @('AnatomyViewerEditor', 'Win64', 'Development', "-Project=$projectFile", '-WaitMutex', '-NoHotReloadFromIDE') 'Compiling the Unreal Editor target'

Write-Host 'Preparing the startup map, cooked material assets, and staged mesh data'
$editorArguments = '"{0}" -run=pythonscript -script="{1}" -unattended -nop4 -NullRHI -NoSplash -AbsLog="{2}"' -f (
    $projectFile.Replace('\', '/'), $prepareScript.Replace('\', '/'), $editorLog.Replace('\', '/'))
$editorResult = Start-Process -FilePath $engine.Editor -ArgumentList $editorArguments `
    -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -Wait -PassThru
if ($editorResult.ExitCode -ne 0 -or -not (Test-Path -LiteralPath $editorLog -PathType Leaf) -or
    -not (Select-String -LiteralPath $editorLog -Pattern 'ANATOMY_PREPARATION_COMPLETE' -SimpleMatch -Quiet)) {
    if (Test-Path -LiteralPath $editorLog -PathType Leaf) {
        Get-Content -LiteralPath $editorLog -Tail 35 | Write-Host
    }
    throw "Unreal content preparation did not finish (exit $($editorResult.ExitCode)). See $editorLog"
}

$arguments = @('BuildCookRun', '-unattended', '-nop4', '-nocompileeditor', "-project=$projectFile", '-target=AnatomyViewer',
    '-platform=Win64', '-clientconfig=Shipping', '-map=/Game/Anatomy/Viewer', '-build', '-cook', '-stage', '-nodebuginfo',
    '-AdditionalCookerOptions=-SkipZenStore', '-pak', '-iostore', '-compressed', '-prereqs', '-package', '-archive', "-archivedirectory=$archive")
$appLocal = Join-Path $engine.Root 'Engine\Binaries\ThirdParty\AppLocalDependencies'
if (Test-Path -LiteralPath $appLocal -PathType Container) {
    $arguments += "-applocaldirectory=$appLocal"
}
Invoke-Batch $engine.Uat $arguments 'Compiling, cooking, staging and archiving Windows Shipping'

$package = @($archive, (Join-Path $archive 'Windows'), (Join-Path $archive 'WindowsNoEditor')) |
    Where-Object { Test-Path -LiteralPath (Join-Path $_ 'AnatomyViewer.exe') -PathType Leaf } |
    Select-Object -First 1
if (-not $package) {
    throw "Could not find the packaged Unreal launcher at $archive"
}
$packagedData = Join-Path $package 'AnatomyViewer\Content\AnatomyData'
foreach ($manifest in @('anatomy.json', 'environments.json')) {
    if (-not (Test-Path -LiteralPath (Join-Path $packagedData $manifest) -PathType Leaf)) {
        throw "Raw staged data is missing $manifest at $packagedData. Review the non-UFS staging settings."
    }
}
$localizedName = (-join (0x89E3, 0x5256, 0x68C0, 0x67E5, 0x5668 | ForEach-Object { [char]$_ })) + '.exe'
$localizedExe = Join-Path $package $localizedName
Invoke-Batch $launcherCompiler @('/nologo', '/target:winexe', '/platform:x64', '/optimize+', '/reference:System.Windows.Forms.dll',
    "/out:$localizedExe", $launcherSource) 'Compiling the Windows launch shortcut'

$versionEntry = Select-String -LiteralPath (Join-Path $PSScriptRoot 'Config\DefaultGame.ini') -Pattern '^ProjectVersion=(.+)$'
if (@($versionEntry).Count -ne 1) {
    throw 'Expected one ProjectVersion in DefaultGame.ini.'
}
$projectVersion = $versionEntry.Matches[0].Groups[1].Value.Trim()
$buildHour = [DateTimeOffset]::UtcNow.ToOffset([TimeSpan]::FromHours(8)).ToString('yyyy-MM-dd HH')
$stampFile = Join-Path $package 'AnatomyViewer\Binaries\Win64\anatomy-build.txt'
[IO.File]::WriteAllText($stampFile, "v$projectVersion · ${buildHour}:00 (UTC+8)", [Text.UTF8Encoding]::new($false))

$zip = Join-Path $runFolder 'AnatomyViewer-Win64.zip'
Invoke-Batch $tar.Source @('-a', '-c', '-f', $zip, '--options', 'zip:hdrcharset=UTF-8', '-C', $package, '.') 'Creating the offline ZIP'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$zipFile = [IO.Compression.ZipFile]::OpenRead($zip)
try {
    $entries = @($zipFile.Entries | ForEach-Object { $_.FullName.TrimStart('.', '/') })
    if ('AnatomyViewer.exe' -notin $entries -or $localizedName -notin $entries -or
        'AnatomyViewer/Binaries/Win64/anatomy-build.txt' -notin $entries) {
        throw "Unable to verify both launchers at the root of the ZIP: $zip"
    }
} finally {
    $zipFile.Dispose()
}
Write-Host "Package: $zip"
Get-FileHash -LiteralPath $zip -Algorithm SHA256
