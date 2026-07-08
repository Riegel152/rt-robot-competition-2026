param(
  [string]$Policy = "exports\rt_robot_cpg_residual_lowvx_stage2_01_model_58.onnx",
  [string]$Output = "logs\mujoco_sim2sim\eval_current_defaults.csv",
  [double]$CpgTargetScale = 0.6,
  [double]$ResidualScale = 1.0,
  [double]$CpgFrequencyHz = 1.0,
  [double[]]$Vx = @(0.02, 0.03, 0.04),
  [switch]$ZeroPolicy,
  [switch]$FootDiagnostics
)
$ErrorActionPreference = "Stop"
Set-Location (Split-Path -Parent $PSScriptRoot)
$CondaPython = if ($env:CONDA_PREFIX) { Join-Path $env:CONDA_PREFIX "python.exe" } else { "" }
$DefaultEnvPython = Join-Path $HOME "miniconda3\envs\env_isaaclab\python.exe"
if ($CondaPython -and (Test-Path $CondaPython)) {
  $PythonExe = $CondaPython
} elseif (Test-Path $DefaultEnvPython) {
  $PythonExe = $DefaultEnvPython
} else {
  $PythonExe = "python"
}
$EvalArgs = @(
  "-m", "rt_robot_isaaclab.scripts.evaluate_mujoco_sim2sim",
  "--policy", $Policy,
  "--cpg_mode", "foot_ik",
  "--action_mode", "cpg_param_residual",
  "--cpg_target_scale_mode", "delta",
  "--cpg_target_scale", "$CpgTargetScale",
  "--residual_scale", "$ResidualScale",
  "--cpg_frequency_hz", "$CpgFrequencyHz",
  "--zero_drift_check",
  "--vx"
)
$EvalArgs += ($Vx | ForEach-Object { "$_" })
$EvalArgs += @("--output", $Output)
if ($ZeroPolicy) {
  $EvalArgs += "--zero_policy"
}
if ($FootDiagnostics) {
  $EvalArgs += "--foot_diagnostics"
}
& $PythonExe @EvalArgs
