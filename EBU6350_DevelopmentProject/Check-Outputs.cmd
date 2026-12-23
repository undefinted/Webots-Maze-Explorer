@echo off
python "%~dp0check_outputs.py" "%~dp0controllers\maze_explorer" --profile both --json "%~dp0output_check.json"
set "check_exit=%errorlevel%"
if not defined CI pause
exit /b %check_exit%
