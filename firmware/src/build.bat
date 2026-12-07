@echo off
REM ============================================================================
REM Windows Build Script for TM4C123 Flight Controller
REM ============================================================================

setlocal enabledelayedexpansion

REM Set paths
set GCC_PATH=C:\Program Files (x86)\GNU Tools Arm Embedded\bin
set TIVAWARE_PATH=..\lib
set COMPILER=gcc
set TARGET=LaunchPadFlightController

REM Add GCC to PATH
set PATH=%GCC_PATH%;%PATH%

REM Check if ARM GCC is available
where arm-none-eabi-gcc >nul 2>&1
if errorlevel 1 (
    echo ERROR: ARM GCC toolchain not found!
    echo Please install from: https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain/gnu-rm
    pause
    exit /b 1
)

echo ========================================
echo Building TM4C123 Flight Controller
echo ========================================
echo.

REM Create build directory
if not exist %COMPILER% mkdir %COMPILER%

REM Build flags
set BUILD_FLAGS=-DUART_DEBUG=0 -DUSE_MAG=1 -DUSE_BARO=1 -DUSE_SONAR=1 -DUSE_LIDAR_LITE=1 -DUSE_FLOW_SENSOR=0 -DONESHOT125=1 -DSTEP_ACRO_SELF_LEVEL=0 -DSTEP_ALTITUDE_HOLD=0 -DSTEP_HEADING_HOLD=0

REM Compile all C files
echo Compiling source files...
for %%f in (*.c) do (
    echo   Compiling: %%f
    arm-none-eabi-gcc -c %%f -DTARGET_IS_BLIZZARD_RB1 -DUART_BUFFERED -DUART_BUFFERED1 %BUILD_FLAGS% -I%TIVAWARE_PATH% -I%TIVAWARE_PATH%/driverlib -I%TIVAWARE_PATH%/utils -o %COMPILER%\%%~nf.o
    if errorlevel 1 (
        echo ERROR: Compilation failed for %%f
        pause
        exit /b 1
    )
)

REM Compile uartstdio
echo.
echo Compiling uartstdio...
arm-none-eabi-gcc -c %TIVAWARE_PATH%/utils/uartstdio.c -DTARGET_IS_BLIZZARD_RB1 -DUART_BUFFERED -DUART_BUFFERED1 -I%TIVAWARE_PATH% -I%TIVAWARE_PATH%/driverlib -o %COMPILER%\uartstdio.o
if errorlevel 1 (
    echo ERROR: Compilation failed for uartstdio
    pause
    exit /b 1
)

REM Link
echo.
echo Linking...
arm-none-eabi-gcc -T %TARGET%.ld -Wl,--gc-sections -Wl,--entry=ResetISR -Wl,--start-group %COMPILER%\*.o %TIVAWARE_PATH%/driverlib/%COMPILER%/libdriver.a -Wl,--end-group -o %COMPILER%\%TARGET%.axf
if errorlevel 1 (
    echo ERROR: Linking failed
    pause
    exit /b 1
)

REM Generate binary
echo.
echo Generating binary...
arm-none-eabi-objcopy -O binary %COMPILER%\%TARGET%.axf %COMPILER%\%TARGET%.bin
if errorlevel 1 (
    echo ERROR: Binary generation failed
    pause
    exit /b 1
)

REM Show size
echo.
echo Size information:
arm-none-eabi-size %COMPILER%\%TARGET%.axf

echo.
echo ========================================
echo Build complete!
echo Output: %COMPILER%\%TARGET%.bin
echo ========================================

REM Optionally flash
set /p FLASH="Flash to device? (y/N): "
if /i "!FLASH!"=="y" (
    echo.
    echo Flashing...
    LMFlash -r -v %COMPILER%\%TARGET%.bin
)

pause