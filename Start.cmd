@echo off
setlocal
pushd "%~dp0"
chcp 65001 >nul
runtime\python.exe -X utf8 app\main.py
if errorlevel 1 pause
popd
