# demo.ps1  Presentation menu for the 6-DOF educational arm.
#
# Start it by double-clicking demo.cmd (next to this file), or in PowerShell:
#     powershell -ExecutionPolicy Bypass -File demo.ps1
# Pick a number, press Enter. Start with 0 (prepare) once, a few minutes before
# the presentation. ROS 2 runs in WSL (Ubuntu-24.04); MATLAB R2024b on Windows.

$ErrorActionPreference = 'Continue'
$repo    = $PSScriptRoot
$matlab  = 'C:\Program Files\MATLAB\R2024b\bin\matlab.exe'
$simDir  = Join-Path $repo '03_Software\matlab_sim'
$media   = Join-Path $repo '05_Media'
$distro  = 'Ubuntu-24.04'
# Cyclone DDS: Fast DDS (the default) stopped finding other nodes in this WSL (2026-12-21).
$rosEnv  = 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && source /opt/ros/jazzy/setup.bash && source ~/eduarm_ws/install/setup.bash'
$github  = 'https://github.com/sami0-2/6dof-educational-robot'

function Invoke-Ros([string]$cmd) {
    # Run a command in WSL with ROS 2 and the workspace sourced; output here.
    wsl -d $distro -- bash -c "$rosEnv && $cmd"
}

function Start-RosWindow([string]$title, [string]$cmd) {
    # Run a long ROS command (launch file) in its own window; closing it stops it.
    $inner = "`$host.UI.RawUI.WindowTitle = '$title'; wsl -d $distro -- bash -c '$rosEnv && $cmd'"
    Start-Process powershell -ArgumentList '-NoExit', '-Command', $inner
}

function Stop-Ros {
    # [x]yz patterns match the processes but not this command line itself.
    wsl -d $distro -- bash -c "pkill -INT -f '[r]os2 launch eduarm'; sleep 4; pkill -f '[g]z sim'; pkill -f '[r]viz2'; pkill -f '[p]arameter_bridge'; true"
    Write-Host 'ROS 2 / Gazebo stopped.' -ForegroundColor Green
}

function Show-Menu {
    Write-Host ''
    Write-Host '  6-DOF Educational Arm - presentation demo' -ForegroundColor Cyan
    Write-Host '  ------------------------------------------' -ForegroundColor Cyan
    Write-Host '   0  Prepare (once, before the talk): stop leftovers, reset ROS, build'
    Write-Host '   1  CAD: open the SolidWorks assembly'
    Write-Host '   2  MATLAB: start it with presentation_demo.m open (run its sections)'
    Write-Host '   3  Results: open the key plots (controllers, robustness, tasks)'
    Write-Host '   4  ROS 2: RViz with joint sliders (no physics)'
    Write-Host '   5  ROS 2: start the Gazebo simulation (+ RViz), wait ~30 s'
    Write-Host '   6  ROS 2: run the demo motion in Gazebo (after 5)'
    Write-Host '   H  ROS 2: start Gazebo with the Tower of Hanoi table, wait ~30 s'
    Write-Host '   T  ROS 2: solve the Tower of Hanoi in Gazebo (after H, ~2 min)'
    Write-Host '   7  ROS 2: stop RViz / Gazebo'
    Write-Host '   8  Backup videos: play one'
    Write-Host '   9  Open the GitHub repository'
    Write-Host '   Q  Quit'
}

function Invoke-Prepare {
    Write-Host 'Checking WSL ...'
    wsl -d $distro -- true
    if ($LASTEXITCODE -ne 0) { Write-Host 'WSL (Ubuntu-24.04) does not start.' -ForegroundColor Red; return }
    Stop-Ros
    Write-Host 'Resetting the ros2 command-line daemon ...'
    Invoke-Ros 'ros2 daemon stop > /dev/null 2>&1; true'
    Write-Host 'Building the ROS 2 workspace ...'
    wsl -d $distro -- bash -c 'source /opt/ros/jazzy/setup.bash && cd ~/eduarm_ws && colcon build --symlink-install 2>&1 | tail -1'
    if (-not (Test-Path $matlab)) { Write-Host "MATLAB not found at $matlab" -ForegroundColor Red }
    $videos = Get-ChildItem (Join-Path $media 'videos') -Filter *.mp4 -ErrorAction SilentlyContinue
    Write-Host ("Backup videos: {0} found" -f @($videos).Count)
    Write-Host 'Ready. Tip: start MATLAB now (2); it takes about a minute.' -ForegroundColor Green
}

function Open-Plots {
    $plots = 'controller\tool_error_waypoints.png', 'controller\joint_error_fast.png',
             'controller\robustness_summary.png', 'tasks\pick_place.png', 'tasks\paint_thickness.png',
             'tasks\hanoi.png'
    foreach ($p in $plots) {
        $f = Join-Path $media $p
        if (Test-Path $f) { Invoke-Item $f } else { Write-Host "missing: $f" -ForegroundColor Yellow }
    }
}

function Play-Video {
    $videos = @(Get-ChildItem (Join-Path $media 'videos') -Filter *.mp4 -ErrorAction SilentlyContinue | Sort-Object Name)
    if ($videos.Count -eq 0) { Write-Host 'No videos in 05_Media\videos.' -ForegroundColor Yellow; return }
    for ($i = 0; $i -lt $videos.Count; $i++) { Write-Host ("   {0}  {1}" -f ($i + 1), $videos[$i].Name) }
    $n = Read-Host 'Video number'
    $k = 0
    if ([int]::TryParse($n, [ref]$k) -and $k -ge 1 -and $k -le $videos.Count) {
        Invoke-Item $videos[$k - 1].FullName
    }
}

while ($true) {
    Show-Menu
    $choice = (Read-Host 'Choose').Trim().ToUpper()
    switch ($choice) {
        '0' { Invoke-Prepare }
        '1' { Invoke-Item (Join-Path $repo '01_Hardware\Assem1.SLDASM') }
        '2' { Start-Process $matlab -ArgumentList '-sd', "`"$simDir`"", '-r', 'edit(''presentation_demo.m'')'
              Write-Host 'MATLAB is starting. In the editor: click in a section, press Ctrl+Enter.' }
        '3' { Open-Plots }
        '4' { Start-RosWindow 'eduarm RViz' 'ros2 launch eduarm_description display.launch.py' }
        '5' { Start-RosWindow 'eduarm Gazebo' 'ros2 launch eduarm_bringup sim.launch.py'
              Write-Host 'Gazebo is starting. When the arm stands upright (about 30 s), choose 6.' }
        '6' { Invoke-Ros 'ros2 run eduarm_bringup demo_trajectory.py' }
        'H' { Start-RosWindow 'eduarm Gazebo Hanoi' 'ros2 launch eduarm_bringup hanoi.launch.py'
              Write-Host 'Gazebo is starting. When the arm stands upright (about 30 s), choose T.' }
        'T' { Invoke-Ros 'ros2 run eduarm_bringup hanoi_task.py' }
        '7' { Stop-Ros }
        '8' { Play-Video }
        '9' { Start-Process $github }
        'Q' { exit }
        default { Write-Host 'Choose 0-9, H, T or Q.' -ForegroundColor Yellow }
    }
}
