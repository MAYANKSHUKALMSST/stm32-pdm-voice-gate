@echo off
setlocal
set ROOT=%~dp0
set CUBEIDE="%ProgramFiles(x86)%\STMicroelectronics\STM32CubeIDE\stm32cubeide.exe"
if exist %CUBEIDE% (
  echo Launching STM32CubeIDE...
  start "STM32CubeIDE" %CUBEIDE% "%ROOT%STM32F407G.ioc"
  goto end
)
set CUBEIDE="%ProgramFiles%\STMicroelectronics\STM32CubeIDE\stm32cubeide.exe"
if exist %CUBEIDE% (
  echo Launching STM32CubeIDE...
  start "STM32CubeIDE" %CUBEIDE% "%ROOT%STM32F407G.ioc"
  goto end
)
echo STM32CubeIDE not found in Program Files.
echo Open STM32F407G.ioc in STM32CubeIDE and generate code.
:end
endlocal
