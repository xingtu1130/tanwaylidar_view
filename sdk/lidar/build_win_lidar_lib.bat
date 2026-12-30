@echo off
setlocal

REM Usage: build_win_lidar_lib.bat [lidar-AMD64^|tanway_lidar^|tanway_lidar_pcl] [--no-pause]
REM Default: SDK / Python library, used together with the real algo-AMD64.lib.
REM tanway_lidar includes an algorithm stub; tanway_lidar_pcl requires PCL.
REM Optional environment: CMAKE_PATH (unquoted executable path), PCL_DIR.
set "TARGET=lidar-AMD64"
if not "%~1"=="" set "TARGET=%~1"
set "RESULT=1"
if not "%TARGET%"=="lidar-AMD64" if not "%TARGET%"=="tanway_lidar" if not "%TARGET%"=="tanway_lidar_pcl" (
    echo Fail: target must be lidar-AMD64, tanway_lidar or tanway_lidar_pcl.
    goto finish
)

REM Resolve paths relative to this script, even when called from another folder.
pushd "%~dp0"
if errorlevel 1 (
    echo Fail: cannot enter the SDK lidar directory.
    goto finish
)
set "BUILD_DIR=%CD%\build"
set "CONFIGURATION=Release"
if not defined CMAKE_PATH set "CMAKE_PATH=cmake"
set "PCL_OPTION="
if defined PCL_DIR set PCL_OPTION="-DPCL_DIR:PATH=%PCL_DIR%"

REM CMake locates the VS toolchain; vcvarsall.bat and a fixed .sln name are unnecessary.
REM Keep the build directory for incremental builds.
"%CMAKE_PATH%" -S . -B "%BUILD_DIR%" -G "Visual Studio 16 2019" -A x64 %PCL_OPTION%
if errorlevel 1 (
    echo Fail: CMake configuration failed. See the errors above.
    goto cleanup
)

REM Build only the requested ABI, and keep compiler diagnostics visible.
"%CMAKE_PATH%" --build "%BUILD_DIR%" --config %CONFIGURATION% --target %TARGET% --parallel
if errorlevel 1 (
    echo Fail: compilation failed. See the errors above.
    goto cleanup
)

set "TARGET_LIB=%BUILD_DIR%\%CONFIGURATION%\%TARGET%.lib"
if not exist "%TARGET_LIB%" (
    echo Fail: expected library was not generated: "%TARGET_LIB%"
    goto cleanup
)

echo Success: generated "%TARGET_LIB%"
if "%TARGET%"=="lidar-AMD64" echo Note: link this SDK / Python library together with algo-AMD64.lib.
if "%TARGET%"=="tanway_lidar" echo Note: this Windows target includes LidarAlgoStub; algorithms are disabled.
set "RESULT=0"
if /I not "%~2"=="--no-pause" start "" "%BUILD_DIR%\%CONFIGURATION%"

:cleanup
popd
:finish
if /I not "%~2"=="--no-pause" pause
exit /b %RESULT%
