@echo off
pushd "%~dp0"
powershell.exe -NoProfile -Command "& ([scriptblock]::Create((Get-Content -Raw -Encoding UTF8 -LiteralPath '.\deploy\show-camera-code.ps1')))"
popd
