$ErrorActionPreference = "Stop"

Start-Transcript -Path (Join-Path $PSScriptRoot "install_wsl2.log") -Append

Write-Host "Enabling Windows Subsystem for Linux..."
dism.exe /online /enable-feature /featurename:Microsoft-Windows-Subsystem-Linux /all /norestart

Write-Host "Enabling Virtual Machine Platform..."
dism.exe /online /enable-feature /featurename:VirtualMachinePlatform /all /norestart

Write-Host "Setting WSL 2 as default..."
wsl --set-default-version 2

Write-Host "Installing Ubuntu 22.04..."
wsl --install -d Ubuntu-22.04

Write-Host ""
Write-Host "WSL setup command finished."
Write-Host "If Windows asks for restart, restart the computer and then open Codex again."

Stop-Transcript
Read-Host "Press Enter to close this installer window"
