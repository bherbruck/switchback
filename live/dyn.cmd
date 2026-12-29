@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
set "MJ=%~1"
echo LIBRARY mujoco.dll>mj.def
echo EXPORTS>>mj.def
for %%f in (mj_loadXML mj_name2id mj_step mj_subtreeVel mj_makeData mj_resetData mj_forward mj_deleteModel mj_deleteData mj_version) do echo %%f>>mj.def
lib /nologo /def:mj.def /machine:x64 /out:mj.lib
cl /nologo /LD /O2 /fp:precise /openmp /EHsc /std:c++17 /I"%MJ%\include" dynamic.cpp mj.lib /link /OUT:dynamic.dll
