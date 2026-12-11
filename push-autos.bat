@echo off
cd /d "%~dp0"
echo ========================================
echo Pushing PathPlanner autos to the robot...
echo ========================================
call gradlew.bat :TeamCode:pushAutos
echo.
echo Done!
pause
