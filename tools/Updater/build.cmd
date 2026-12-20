@echo off
rem Build VacuumGaugeUpdater.exe with the C# compiler of .NET Framework 4 (included in Windows)
cd /d "%~dp0"
"%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /codepage:65001 /optimize+ /target:exe ^
    /out:VacuumGaugeUpdater.exe /reference:System.Management.dll VacuumGaugeUpdater.cs
if errorlevel 1 (
    echo Build failed
    exit /b 1
)
echo Built VacuumGaugeUpdater.exe
