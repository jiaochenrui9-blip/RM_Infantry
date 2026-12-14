@echo off
chcp 65001 >nul
cd /d "%~dp0"
set ROOT=%~dp0..
echo 正在用 PyInstaller 打包 RM-Tuner.exe ...
rem 界面文件打进 tuner\web；4 个 config 头打一份快照进 config\，exe 找不到工程源码时才用它
python -m PyInstaller --noconfirm --onefile --windowed --name "RM-Tuner" --clean ^
  --icon "tuner\web\favicon.ico" ^
  --add-data "tuner\web;tuner\web" ^
  --add-data "%ROOT%\Test_Module\Gimbal\Gimbal_test_RS05\App\gimbal\gimbal_config.h;config" ^
  --add-data "%ROOT%\Test_Module\Gimbal\Gimbal_test_RS05\App\shoot\shoot_config.h;config" ^
  --add-data "%ROOT%\Test_Module\Gimbal\Gimbal_test_RS05\App\ins\ins_config.h;config" ^
  --add-data "%ROOT%\F405_Project\Chassis_test\Chassis_3508\App\chassis_config.h;config" ^
  main.py
if %ERRORLEVEL% NEQ 0 (
    echo 打包失败：检查是否装了 PyInstaller 和 pyserial
    pause
    exit /b 1
)
echo 打包完成：dist\RM-Tuner.exe
pause
