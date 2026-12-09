@echo off
setlocal
pushd "%~dp0" || exit /b 1
where py >nul 2>&1
if not errorlevel 1 (
    py -3 bridge_motion.py --open --record
) else (
    python bridge_motion.py --open --record
)
if errorlevel 1 pause
popd
