@echo off
rem free-router fork: build the native freerouting-cli.exe on Windows, with profile-guided
rem optimisation as in the upstream release workflow (.github/workflows/create-release.yml).
rem
rem Needs: Oracle GraalVM for JDK 25 (GRAALVM_HOME, PGO is not in GraalVM CE) and the Visual Studio
rem C++ build tools (found with vswhere). Usage:
rem
rem   set GRAALVM_HOME=C:\path\to\graalvm-jdk-25
rem   scripts\build\free-router-native-windows.cmd [output dir]
rem
rem Output: freerouting-cli.exe in the output dir (default build\dist\freerouting-cli). Only the exe is
rem needed; the DLLs native-image puts next to it are for AWT, which the CLI does not load.
rem
rem After vcvars64 the current directory is not searched for programs, so every program is called
rem by its full path.

setlocal
if "%GRAALVM_HOME%"=="" (
  echo GRAALVM_HOME is not set 1>&2
  exit /b 2
)
pushd "%~dp0..\.." || exit /b 2
set "ROOT=%CD%"
set "OUT=%~1"
if "%OUT%"=="" set "OUT=%ROOT%\build\dist\freerouting-cli"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
  echo vswhere.exe not found: install the Visual Studio C++ build tools 1>&2
  goto fail
)
set "PATH=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer;%PATH%"
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSDIR=%%i"
if "%VSDIR%"=="" (
  echo no Visual Studio installation with the C++ x64 tools 1>&2
  goto fail
)
rem vcvars64 may change the current directory (to VSCMD_START_DIR or %USERPROFILE%\source)
set "VSCMD_START_DIR=%ROOT%"
call "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" >nul
cd /d "%ROOT%" || goto fail
where cl >nul 2>nul || (
  echo cl.exe not on PATH after vcvars64 1>&2
  goto fail
)

set "JAVA_HOME=%GRAALVM_HOME%"
set GRADLE=call "%ROOT%\gradlew.bat" --no-daemon -Porg.gradle.java.installations.auto-download=false "-Porg.gradle.java.installations.paths=%GRAALVM_HOME%"
set "NATIVE=%ROOT%\build\native\nativeCompile"

echo ^> instrumented build
%GRADLE% nativeCompile --pgo-instrument || goto fail

echo ^> training run
if exist "%ROOT%\default.iprof" del "%ROOT%\default.iprof"
"%NATIVE%\freerouting-cli-instrumented.exe" -de "%ROOT%\fixtures\Issue508-DAC2020_bm01.dsn" -do "%ROOT%\build\train_pgo.ses" -mp 1 --gui.enabled=false --usage_and_diagnostic_data.disable_analytics=true
if not exist "%ROOT%\default.iprof" (
  echo the training run wrote no default.iprof 1>&2
  goto fail
)
if not exist "%ROOT%\src\pgo-profiles\main" mkdir "%ROOT%\src\pgo-profiles\main"
move /y "%ROOT%\default.iprof" "%ROOT%\src\pgo-profiles\main\default.iprof" >nul || goto fail

echo ^> optimised build
%GRADLE% nativeCompile || goto fail

if not exist "%OUT%" mkdir "%OUT%"
copy /y "%NATIVE%\freerouting-cli.exe" "%OUT%\freerouting-cli.exe" >nul || goto fail
echo ^> %OUT%\freerouting-cli.exe
popd
exit /b 0

:fail
popd
exit /b 1
