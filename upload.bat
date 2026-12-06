@echo off
set "PIO=%USERPROFILE%\.platformio\penv\Scripts\platformio.exe"

if not exist "%PIO%" (
    echo [ERROR] Could not find platformio.exe at:
    echo %PIO%
    pause
    exit /b 1
)

:menu
cls
echo ==========================================
echo        PlatformIO Upload Selector
echo ==========================================
echo  [1] COM12 - esp32-s3-gcsio
echo  [2] COM13 - esp32-cyd
echo  [3] Both  - Upload to COM12 then COM13
echo  [Q] Quit
echo ==========================================
choice /c 123Q /n /m "Select target to upload: "

if errorlevel 4 exit /b 0
if errorlevel 3 goto upload_both
if errorlevel 2 goto upload_cyd
if errorlevel 1 goto upload_s3

:upload_s3
echo.
echo Uploading esp32-s3-gcsio to COM12...
"%PIO%" run -e esp32-s3-gcsio -t upload --upload-port COM12
goto done

:upload_cyd
echo.
echo Uploading esp32-cyd to COM13...
"%PIO%" run -e esp32-cyd -t upload --upload-port COM13
goto done

:upload_both
echo.
echo [1/2] Uploading esp32-s3-gcsio to COM12...
"%PIO%" run -e esp32-s3-gcsio -t upload --upload-port COM12
echo.
echo [2/2] Uploading esp32-cyd to COM13...
"%PIO%" run -e esp32-cyd -t upload --upload-port COM13
goto done

:done
echo.
pause
goto menu
