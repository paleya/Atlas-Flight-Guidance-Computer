@echo off
setlocal
pushd "%~dp0..\output" || goto failed
set "app=Atlas-Package-Manager"
set "archive=Atlas-Package-Manager-Windows-x64.zip"
if exist "%app%\%app%.exe" goto launch

if not exist "%app%\" mkdir "%app%" || goto failed
rem Extract the executable last so an interrupted runtime extraction can be retried.
"%SystemRoot%\System32\tar.exe" -xf "%archive%" -C "%app%" _internal || goto failed
"%SystemRoot%\System32\tar.exe" -xf "%archive%" -C "%app%" "%app%.exe" || goto failed

:launch
start "" "%app%\%app%.exe" || goto failed
popd
exit /b 0

:failed
echo Could not open Atlas Package Manager. Check the Windows x64 ZIP in the output folder.
pause
exit /b 1
