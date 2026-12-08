@echo off
rem ============================================================
rem  Zybo Z7-20 LiFi receiver - one-click build (Windows, Vivado/Vitis 2022.2)
rem    1) Vivado : block design + bitstream + XSA
rem    2) Vitis  : FSBL + FreeRTOS BSP + app + BOOT.BIN
rem  Output: zybo\build\sd\BOOT.BIN  -> copy to the root of the SD card
rem
rem  Different install path:  set XILINX_ROOT=D:\Xilinx
rem  Parallel jobs:           build_all.bat 8
rem ============================================================
setlocal
set LIFI_BATCH=1
if "%XILINX_ROOT%"=="" set XILINX_ROOT=C:\Xilinx
set VIVADO=%XILINX_ROOT%\Vivado\2022.2\bin\vivado.bat
set XSCT=%XILINX_ROOT%\Vitis\2022.2\bin\xsct.bat
set JOBS=%1
if "%JOBS%"=="" set JOBS=4

if not exist "%VIVADO%" (
  echo [ERROR] Vivado not found: %VIVADO%
  echo         run "set XILINX_ROOT=<install dir>" first
  exit /b 1
)
if not exist "%XSCT%" (
  echo [ERROR] XSCT not found: %XSCT%
  exit /b 1
)

cd /d "%~dp0"
if not exist build mkdir build

echo.
echo ===== [1/2] Vivado (synthesis + implementation, about 10-20 min) =====
call "%VIVADO%" -mode batch -nojournal -log build\vivado.log -source vivado\build_hw.tcl -tclargs %JOBS%
if errorlevel 1 goto fail
if not exist build\lifi_zybo.xsa goto fail

echo.
echo ===== [2/2] Vitis (platform + app + BOOT.BIN, about 3-5 min) =====
call "%XSCT%" vitis\build_sw.tcl
if errorlevel 1 goto fail
if not exist build\sd\BOOT.BIN goto fail

echo.
echo ============================================================
echo  DONE: %~dp0build\sd\BOOT.BIN
echo  Copy BOOT.BIN to the SD card root (FAT32), set JP5 = SD, power on.
echo ============================================================
exit /b 0

:fail
echo.
echo [FAILED] see build\vivado.log or the messages above.
exit /b 1
