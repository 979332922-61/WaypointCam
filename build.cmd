@echo off
pushd "%~dp0src"
if not exist "..\dist" mkdir "..\dist"
"%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:winexe /optimize+ /r:System.Windows.Forms.dll /r:System.Drawing.dll /r:System.Web.Extensions.dll /resource:samples.json,samples.json /out:"..\dist\WaypointCam.exe" CamExport.cs StepSolid.cs MatProject.cs Geometry.cs Studio.cs Files.cs Designer.cs CoordinateGrid.cs Simulation.cs
set rc=%errorlevel%
popd
exit /b %rc%

