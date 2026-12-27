# Webots Maze Explorer

A Python controller for exploring an unknown maze in Webots, mapping walls, reading numbered signs and correcting position after wheel slip.

## Demo | maze941

[![Ice crossing and position recovery — click for full video](demo/ice-recovery.gif)](demo/EBU6350_Group21_Final.mp4?raw=true)

**[Open full demo · 4:35 · English captions](demo/EBU6350_Group21_Final.mp4?raw=true)** · [MP4 file](demo/EBU6350_Group21_Final.mp4) · [Launch guide](#launch-on-windows)

The preview shows 02:16–02:34. Confidence drops to 0.343, below the 0.35 threshold. Two views of the wall confirm a 3.49 cm position correction.

| Time | What to watch |
| --- | --- |
| 00:05 | Maze name and console excerpt |
| 00:35 | Reading sign 4 |
| 02:17 | Approaching ice |
| 02:24 | Confidence falls below the monitoring threshold |
| 02:33 | Wall-based correction and resumed exploration |
| 04:22 | Entering the goal |

## Launch on Windows

Use **Webots R2025a** and **Python 3.12**. Run these blocks in one PowerShell session. The video shows maze941, the bundled example is maze290, and new runs use random mazes.

### 1. Get the project

Skip this step if already cloned. Your GitHub account needs access to the private repository.

~~~powershell
git clone https://github.com/undefinted/Webots-Maze-Explorer.git
Set-Location .\Webots-Maze-Explorer
~~~

### 2. Configure Python and Webots

Open PowerShell in the repository root. Adjust the executable paths on other machines.

~~~powershell
$repo = (Get-Location).Path
$python = 'D:\Programs\ANACONDA\python.exe'
$webots = 'D:\Program Files\Webots\msys64\mingw64\bin\webots.exe'
$source = Join-Path $repo 'EBU6350_DevelopmentProject'
if (!(Test-Path "$source\worlds\random_maze.wbt")) { throw 'Start in the repository root.' }
& $webots --version
& $python --version
& $python -m pip install -r "$source\requirements.txt"
& $python -c "import numpy, PIL; print(numpy.__version__, PIL.__version__)"
~~~

In Webots **Tools → Preferences**, set **Python command** to the same Python executable. Close Webots before the next step. Opening the world launches both controllers automatically; do not start maze_explorer.py separately.

### 3. Start a live demo at normal speed

Repeat this block for each run. A fresh copy keeps the bundled logs intact. Keep the printed folder path for checking results.

~~~powershell
$run = Join-Path $env:TEMP ("MazeExplorer-" + [guid]::NewGuid().ToString('N'))
Copy-Item -LiteralPath $source -Destination $run -Recurse
Set-Location -LiteralPath $run
$world = Join-Path $run 'worlds\random_maze.wbt'
Write-Host "Run folder: $run"
& $webots --mode=realtime --stdout --stderr $world
~~~

Check the console for the maze name. Watch the robot explore and read signs. A monitoring event is not guaranteed on every maze. Close Webots without saving the world after the run.

### 4. Other launch modes

Replace the **last line** of step 3 with **one** of these alternatives:

~~~powershell
# Start paused, position the camera, then press Play
& $webots --mode=pause $world
~~~

~~~powershell
# Accelerated simulation with the 3D view
& $webots --mode=fast --stdout --stderr $world
~~~

~~~powershell
# Accelerated test without rendering the main 3D view
& $webots --mode=fast --no-rendering --batch --stdout --stderr $world
~~~

These modes change simulation playback, not motor settings. Alternatively, use **File → Open World** to open the copied worlds/random_maze.wbt and press Play.

### 5. Verify the completed run

After Webots stops, check that the files have fresh timestamps, not just the sample data copied at startup.

~~~powershell
Set-Location -LiteralPath $run
Get-Item .\controllers\maze_explorer\run_status.json
Get-Content .\controllers\maze_explorer\run_status.json
& $python .\check_outputs.py controllers/maze_explorer --profile both --json output_check.json
Write-Host "Checker exit code: $LASTEXITCODE"
~~~

Look for **goal_reached** in the status and **ALL PYTHON CHECKS PASSED** with exit code **0**. The checker validates output files, not navigation accuracy. MATLAB is not required.

### Play the full demo locally

~~~powershell
Start-Process (Join-Path $repo 'demo\EBU6350_Group21_Final.mp4')
~~~

## Check example outputs

To check the original example independently after step 2:

~~~powershell
Push-Location $source
& $python .\check_outputs.py controllers/maze_explorer --profile both --json output_check.json
Pop-Location
~~~

This checks file structure, not navigation performance. See the [controller](EBU6350_DevelopmentProject/controllers/maze_explorer/) and [Python workflow](EBU6350_DevelopmentProject/PYTHON_WORKFLOW.txt).
