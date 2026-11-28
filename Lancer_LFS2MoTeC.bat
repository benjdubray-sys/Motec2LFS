@echo off
rem Lanceur de diagnostic : affiche les messages d'erreur dans cette fenetre.
cd /d "%~dp0"
echo Lancement de LFS2MoTeC...
python "LFS2MoTeC.pyw"
if not errorlevel 1 goto fin
py "LFS2MoTeC.pyw"
if not errorlevel 1 goto fin
echo.
echo Impossible de lancer Python (voir les messages ci-dessus).
echo Reinstalle Python depuis https://www.python.org/downloads/ en cochant "Add python.exe to PATH".
:fin
echo.
pause
