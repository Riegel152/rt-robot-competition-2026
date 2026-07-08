if (-not $env:OMNI_KIT_ACCEPT_EULA) {
    Write-Error "Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA."
    exit 2
}
conda run -n env_isaaclab python -m rt_robot_isaaclab.scripts.check_install

