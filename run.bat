@echo off
setlocal
rem ===========================================================================
rem  Urban Traffic Simulator - one-shot build & run (Windows).
rem
rem    run.bat                     build (if needed) and play the 3D sandbox
rem    run.bat <scenario>          start in rush_hour, highway, roundabout,
rem                                boulevard, emergency, t_junction or sandbox,
rem                                or a real place: osm_hcmc, osm_shibuya, osm_berlin
rem    run.bat test                run the headless QA suite (about 4 minutes)
rem    run.bat classic             the 2D simulator, small_map on :8080
rem    run.bat classic <map.geojson> [port]
rem    run.bat rebuild [...]       wipe build\ first, then as above
rem
rem  Needs CMake + a compiler (Ninja + g++ from MinGW-w64). If they aren't on
rem  PATH this script also looks in C:\mingw64\bin.
rem ===========================================================================

rem Always run from the repo root (this script's own folder).
cd /d "%~dp0"

rem Make the MinGW toolchain reachable even if it isn't on the system PATH.
where cmake >nul 2>&1 || set "PATH=C:\mingw64\bin;%PATH%"
where g++ >nul 2>&1 || if exist C:\mingw64\bin\g++.exe set "PATH=C:\mingw64\bin;%PATH%"
where cmake >nul 2>&1
if errorlevel 1 (
    echo [error] cmake was not found on PATH or in C:\mingw64\bin.
    echo         Install CMake + MinGW-w64, or edit the PATH line in this script.
    exit /b 1
)

rem The compiler's own runtime DLLs first: another program's libstdc++ may be on
rem PATH too, and the classic simulator will not start with the wrong one.
for %%G in (g++.exe) do if not "%%~dp$PATH:G"=="" set "PATH=%%~dp$PATH:G;%PATH%"

rem ---- parse args ----
if /i "%~1"=="rebuild" (
    echo Removing build\ for a clean rebuild...
    if exist build rmdir /s /q build
    shift
)
set "MODE=sandbox"
set "TARGET=traffic_sandbox"
if /i "%~1"=="test" (
    set "MODE=test"
    set "TARGET=qa_simulation_suite"
)
if /i "%~1"=="classic" (
    set "MODE=classic"
    shift
)
rem A map file has always meant the 2D simulator.
if /i "%~x1"==".geojson" set "MODE=classic"
if "%MODE%"=="classic" set "TARGET=traffic_simulator"

rem ---- configure (first time only) ----
if exist build\CMakeCache.txt goto build
echo Configuring CMake ^(Ninja^)...
cmake -S . -B build -G Ninja
if not errorlevel 1 goto build
echo Ninja generator failed; retrying with the default generator...
if exist build\CMakeCache.txt del build\CMakeCache.txt
if exist build\CMakeFiles rmdir /s /q build\CMakeFiles
cmake -S . -B build
if errorlevel 1 (
    echo [error] CMake configuration failed. See the messages above.
    exit /b 1
)

:build
echo Building %TARGET%...
cmake --build build --target %TARGET%
if errorlevel 1 (
    echo [error] Build failed. See the compiler messages above.
    exit /b 1
)
if not exist "build\%TARGET%.exe" (
    echo [error] build\%TARGET%.exe was not produced.
    exit /b 1
)

rem ---- run ----
if "%MODE%"=="test" (
    build\qa_simulation_suite.exe
    exit /b
)
if "%MODE%"=="sandbox" (
    rem It opens the browser by itself, and takes the next port if 8080 is busy.
    if "%~1"=="" ( build\traffic_sandbox.exe ) else ( build\traffic_sandbox.exe --scenario "%~1" )
    exit /b
)

set "MAP=data\maps\small_map.geojson"
set "PORT=8080"
if not "%~1"=="" set "MAP=%~1"
if not "%~2"=="" set "PORT=%~2"
echo.
echo ============================================================
echo   Serving %MAP%
echo   Open http://localhost:%PORT%   ^(Ctrl+C here to stop^)
echo ============================================================
echo.
rem Open the browser a moment later, once the server has bound the port.
start "" cmd /c "timeout /t 2 /nobreak >nul & start http://localhost:%PORT%"

build\traffic_simulator.exe "%MAP%" %PORT%
