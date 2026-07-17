$ErrorActionPreference = "Stop"

Start-Transcript -Path (Join-Path $PSScriptRoot "install_wsl_component.log") -Append

Write-Host "Installing Microsoft WSL package..."
winget install --id Microsoft.WSL -e --accept-package-agreements --accept-source-agreements

Write-Host "Installing Ubuntu 22.04..."
wsl --install -d Ubuntu-22.04

Write-Host "WSL component installation finished."
Write-Host "If Ubuntu opens and asks for a UNIX username/password, create them manually."

Stop-Transcript
Read-Host "Press Enter to close this installer window"
