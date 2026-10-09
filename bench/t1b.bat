@echo off
REM ==========================================================================
REM  t1b.bat - the T1b benchmark (ATK docs\CUED_DF_PLAN.md section 13): what
REM  a retune costs and whether a calibration can be CACHED per frequency.
REM  Hops f0 -> f0+delta -> f0 (100 kHz, 500 kHz, 1 MHz, 300 MHz) ten times
REM  each, calibrating on the internal noise source after every tune, then
REM  answers from the records: do the delays survive, is the PLL phase
REM  repeatable at the same frequency, what would a cached entry cost.
REM  No antennas needed. Takes a few minutes.
REM
REM  Needs a Python with numpy: ATK's own (envs\atk_core) is used if found.
REM  Output: bench\t1b_first_light.json (the numbers) and .log (the report).
REM  Extra arguments are passed on, e.g.  t1b.bat --gain 144
REM ==========================================================================
setlocal
cd /d "%~dp0.."
set "PY="
if exist "%~dp0..\..\ATK - Current_test\envs\atk_core\Scripts\python.exe" set "PY=%~dp0..\..\ATK - Current_test\envs\atk_core\Scripts\python.exe"
if not defined PY if exist "%~dp0..\..\ATK\envs\atk_core\Scripts\python.exe" set "PY=%~dp0..\..\ATK\envs\atk_core\Scripts\python.exe"
if not defined PY set "PY=python"
echo Using %PY%
echo Running T1b - a few minutes; the report is written to bench\t1b_first_light.log
"%PY%" bench\t1b_cache_validity.py --device kraken --f0 452e6 --gain 280 --out bench\t1b_first_light.json %* > bench\t1b_first_light.log 2>&1
>> bench\t1b_first_light.log echo exit=%ERRORLEVEL%
type bench\t1b_first_light.log
pause
