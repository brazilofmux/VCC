@echo off
:: Build VCC. "Build.bat logging" builds it with logging.
:: MSBuild doesn't notice that switch: clean first when changing between the two.

set _CL_=
if "%1"=="logging" set _CL_=/DUSE_LOGGING
set VCC_CONFIG=Release
if exist "%VSINSTALLDIR%\MSBuild\Current\Bin\MSBuild.exe" (
  msbuild vcc.sln /m /p:Configuration=%VCC_CONFIG% /p:Platform=x86
  if not errorlevel 1 (
    echo Find VCC binaries in %cd%\__bin\Win32\%VCC_CONFIG%
  )
) else (
  echo Build must be run from a Developer Command Prompt for Visual Studio
)
