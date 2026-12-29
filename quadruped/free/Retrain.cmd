@echo off
setlocal
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.local\bin;%PATH%"
set "PYTHONDONTWRITEBYTECODE=1"
python -c "import torch; assert torch.cuda.is_available(); print(torch.cuda.get_device_name())"
if errorlevel 1 goto failed
if exist rerun (
 echo Move or rename the previous rerun folder first. The recorded policy will remain intact.
 exit /b 1
)
mkdir rerun
for %%i in (bank.npz previous.npz train.py pool.cpp build.cmd) do copy /y "%%i" "rerun\%%i" >nul
for %%i in (world.py physical.xml) do copy /y "..\%%i" "rerun\%%i" >nul
cd rerun
uv run -q --python 3.12 --with mujoco==4.2.0 python -c "import mujoco,pathlib; print(pathlib.Path(mujoco.__file__).parent)" > mjpath.txt
if errorlevel 1 goto failed
set /p MJ=<mjpath.txt
python world.py
if errorlevel 1 goto failed
call build.cmd "%MJ%"
if errorlevel 1 goto failed
python train.py "%MJ%" 100 10343
if errorlevel 1 goto failed
echo New training data and weights are in the rerun folder.
exit /b 0
:failed
echo Training requires CUDA PyTorch, numpy, uv and Visual Studio 2022 Build Tools with C++.
pause
exit /b 1
