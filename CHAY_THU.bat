@echo off
setlocal EnableExtensions
chcp 65001 >nul
set "PYTHONIOENCODING=utf-8"
cd /d "%~dp0"
title VaiNest - Chay thu de bai

rem ================================================================
rem  CACH DUNG (khong can biet lap trinh):
rem   - Cach 1: KEO THA 1 hoac nhieu file de bai .json vao file nay.
rem   - Cach 2: Bam dup file nay, keo file .json vao cua so, bam Enter.
rem  Ket qua luu trong thu muc ket_qua\ va hinh tu mo len trinh duyet.
rem ================================================================

rem So giay toi da cho moi de (de thi gioi han 120 giay/bo)
set "SEC=30"
if defined VAINEST_SEC set "SEC=%VAINEST_SEC%"

rem ---- Tim Python ----
set "PY="
if exist "%LOCALAPPDATA%\Python\bin\python.exe" set "PY=%LOCALAPPDATA%\Python\bin\python.exe"
if not defined PY (where py >nul 2>nul && set "PY=py")
if not defined PY (where python >nul 2>nul && set "PY=python")
if not defined PY (
  echo [LOI] Khong tim thay Python. Cai Python tai https://www.python.org roi chay lai.
  goto :end
)

if not exist "solver\nester.exe" (
  echo [LOI] Chua co solver\nester.exe.
  echo       Mo terminal tai thu muc nay va go: mingw32-make PYTHON=python
  goto :end
)

if not exist "ket_qua" mkdir "ket_qua"

if "%~1"=="" goto :ask

:loop
if "%~1"=="" goto :done
call :solve "%~f1"
shift
goto :loop

:ask
echo ==========================================================
echo   VaiNest - Chay thu de bai (file .json)
echo ==========================================================
echo   Keo tha file de bai .json vao cua so nay roi bam Enter
echo   (hoac go duong dan file).
echo.
set "INP="
set /p "INP=File de bai: "
if not defined INP goto :end
set "INP=%INP:"=%"
set "T="
set /p "T=So giay toi da (bam Enter = %SEC% giay): "
if defined T set "SEC=%T%"
call :solve "%INP%"
goto :done

:solve
set "F=%~f1"
set "N=%~n1"
if not exist "%F%" (
  echo [LOI] Khong thay file: %F%
  exit /b 1
)
set "OUT=ket_qua\%N%_out.json"
set "SVG=ket_qua\%N%.svg"
echo.
echo ----------------------------------------------------------
echo  De bai : %F%
echo  Dang giai toi da %SEC% giay, vui long doi...
echo ----------------------------------------------------------
rem Chep sang ten tam khong dau de solver doc duoc ca ten file tieng Viet
copy /y "%F%" "ket_qua\_tam_vao.json" >nul
if exist "ket_qua\_tam_ra.json" del /q "ket_qua\_tam_ra.json"
"solver\nester.exe" "ket_qua\_tam_vao.json" "ket_qua\_tam_ra.json" --time %SEC% --quiet
if errorlevel 1 (
  echo [LOI] Solver khong giai duoc - kiem tra lai dinh dang file de bai.
  del /q "ket_qua\_tam_vao.json" >nul 2>nul
  exit /b 1
)
move /y "ket_qua\_tam_ra.json" "%OUT%" >nul
del /q "ket_qua\_tam_vao.json" >nul 2>nul
echo.
echo ================ KET QUA CHAM (checker) ================
"%PY%" checker\check.py "%F%" "%OUT%"
"%PY%" tools\render.py "%F%" "%OUT%" "%SVG%" --title "%N%" >nul 2>nul
echo ========================================================
echo  File toa do ket qua : %OUT%
echo  Hinh bo cuc         : %SVG%
if exist "%SVG%" if not defined VAINEST_NO_OPEN start "" "%SVG%"
exit /b 0

:done
echo.
echo Xong! Muon xem dep hon: mo https://vainest-web.vercel.app/
echo   bam "Chon input" (file de bai) va "Chon output" (file *_out.json trong ket_qua).

:end
echo.
pause
