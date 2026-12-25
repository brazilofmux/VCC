@echo off
:: Build with logging, then without: the last one is what stays in __bin

set VCC_CONFIG=Release
if exist "%VSINSTALLDIR%\MSBuild\Current\Bin\MSBuild.exe" (
  msbuild vcc.sln /t:Clean /p:Configuration=%VCC_CONFIG% /p:Platform=x86
  call Build.bat logging
  if errorlevel 1 exit /b 1
  msbuild vcc.sln /t:Clean /p:Configuration=%VCC_CONFIG% /p:Platform=x86
  call Build.bat
) else (
  echo Build must be run from a Developer Command Prompt for Visual Studio
)
