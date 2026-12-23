# Webots Maze Explorer

A Python controller for exploring an unknown maze in Webots, mapping walls, reading numbered signs and correcting position after wheel slip.

## Demo | maze941

[Download the English-captioned MP4 (4:35)](demo/EBU6350_Group21_Final.mp4?raw=true)

| Time | What to watch |
| --- | --- |
| 00:05 | Maze name and console excerpt |
| 00:35 | Reading sign 4 |
| 02:17 | Approaching ice |
| 02:24 | Confidence falls below the monitoring threshold |
| 02:33 | Wall-based correction and resumed exploration |
| 04:22 | Entering the goal |

## Run

Use Webots R2025a and Python 3.12. Work in a fresh copy to preserve the example logs.

~~~sh
cd EBU6350_DevelopmentProject
python -m pip install -r requirements.txt
~~~

Configure Webots to use the same interpreter. Open **worlds/random_maze.wbt**, press Play and close without saving. Random runs may differ from the demo.

## Check example outputs

Before running the simulation, from the project directory:

~~~sh
python check_outputs.py controllers/maze_explorer --profile both --json output_check.json
~~~

This checks file structure, not navigation performance. See the [controller](EBU6350_DevelopmentProject/controllers/maze_explorer/) and [Python workflow](EBU6350_DevelopmentProject/PYTHON_WORKFLOW.txt).
