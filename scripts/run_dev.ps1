param(
    [switch]$NoBuild,
    [switch]$NoColcon,
    [string]$BaseImage = $(if ($env:BASE_IMAGE) { $env:BASE_IMAGE } else { "ros:humble-ros-base" }),
    [string]$ImageName = $(if ($env:IMAGE_NAME) { $env:IMAGE_NAME } else { "imu-yzf143-ros2:dev" }),
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$Command
)
$ErrorActionPreference = "Stop"
$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$ContainerWorkspace = "/workspaces/ros2_ws"
if (-not (Get-Command docker -ErrorAction SilentlyContinue)) { Write-Error "docker not found." }

$needBuild = -not $NoBuild
if (-not $needBuild) { docker image inspect $ImageName *> $null; if ($LASTEXITCODE -ne 0) { $needBuild = $true } }
if ($needBuild) {
    docker build --build-arg "BASE_IMAGE=$BaseImage" --build-arg "USER_ID=1000" --build-arg "GROUP_ID=1000" `
        -t $ImageName -f (Join-Path $ProjectRoot "docker/Dockerfile") $ProjectRoot
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

$dockerArgs = @("run", "--rm")
if (-not [Console]::IsInputRedirected -and -not [Console]::IsOutputRedirected) { $dockerArgs += "-it" }
$dockerArgs += @("-v", "${ProjectRoot}:${ContainerWorkspace}/src/imu_yzf143_ros2", "-w", $ContainerWorkspace, $ImageName)
if ($Command -and $Command.Count -gt 0) {
    $dockerArgs += $Command
} elseif (-not $NoColcon) {
    $dockerArgs += @("bash", "-lc", "colcon build --symlink-install --packages-select imu_yzf143_ros2 && source install/setup.bash; exec /bin/bash")
} else {
    $dockerArgs += "/bin/bash"
}
& docker @dockerArgs
exit $LASTEXITCODE
