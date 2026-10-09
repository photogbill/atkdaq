@echo off
REM ==========================================================================
REM  first_light.bat - the KrakenSDR connectivity check, double-clickable.
REM  Runs atkdaq enum, probe, probe --retune-test (T1b) and a 3-second `run`
REM  (the path ATK uses) and writes all of it to bench\first_light.log
REM  beside this file. No antennas needed: the calibration uses the
REM  Kraken's internal noise source.
REM
REM  NOTE "> file echo ..." puts the redirect FIRST on purpose: written as
REM  "echo exit=0>> file", cmd reads "0>>" as a redirect of handle 0 and the
REM  line never reaches the log (the first version of this file lost every
REM  zero exit code that way).
REM ==========================================================================
setlocal
set "LOG=%~dp0first_light.log"
set "EXE=%~dp0..\bin\atkdaq.exe"
> "%LOG%" echo atkdaq first light  %DATE% %TIME%
>> "%LOG%" echo.
>> "%LOG%" echo ===== version =====
"%EXE%" version >> "%LOG%" 2>&1
>> "%LOG%" echo.
>> "%LOG%" echo ===== enum =====
echo Running atkdaq enum ...
"%EXE%" enum >> "%LOG%" 2>&1
>> "%LOG%" echo exit=%ERRORLEVEL%
>> "%LOG%" echo.
>> "%LOG%" echo ===== probe =====
echo Running atkdaq probe ...
"%EXE%" probe >> "%LOG%" 2>&1
>> "%LOG%" echo exit=%ERRORLEVEL%
>> "%LOG%" echo.
>> "%LOG%" echo ===== probe --retune-test =====
echo Running atkdaq probe --retune-test ...
"%EXE%" probe --retune-test >> "%LOG%" 2>&1
>> "%LOG%" echo exit=%ERRORLEVEL%
>> "%LOG%" echo.
>> "%LOG%" echo ===== run --seconds 3 (frames discarded, status kept) =====
echo Running atkdaq run for 3 seconds ...
"%EXE%" run --no-stdin --seconds 3 > NUL 2>> "%LOG%"
>> "%LOG%" echo exit=%ERRORLEVEL%
>> "%LOG%" echo.
>> "%LOG%" echo ===== DONE =====
echo Done. Results are in %LOG%
timeout /t 5 >nul
