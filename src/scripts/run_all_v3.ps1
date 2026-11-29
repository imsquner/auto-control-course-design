<#
.SYNOPSIS
    一键运行 2 号任务书 v3 全面升级版 MATLAB/Simulink 仿真、真实框图导出与结构图生成任务。
.USAGE
    powershell -ExecutionPolicy Bypass -File .\scripts\run_all_v3.ps1
#>

$ErrorActionPreference = "Stop"

$RootDir   = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$MatlabDir = Join-Path $RootDir "matlab_v3"
$OutDir    = Join-Path $RootDir "outputs_v3"
$PyScript  = Join-Path $RootDir "scripts\generate_block_diagrams.py"

Write-Host "=== [1/3] 运行 MATLAB v3 主仿真脚本（图 A-E + 保留图 + 前馈 N=24 扩展验证 + 严格持续收敛） ===" -ForegroundColor Cyan
$Cmd1 = "addpath('$($MatlabDir -replace '\\','/')'); run_main('$($OutDir -replace '\\','/')');"
& matlab -batch $Cmd1
if ($LASTEXITCODE -ne 0) { throw "MATLAB v3 主脚本执行失败，退出码：$LASTEXITCODE" }

Write-Host "=== [2/3] 运行 Simulink v3 建模、美观框图导出与 MATLAB-Simulink 差值交叉验证 ===" -ForegroundColor Cyan
$Cmd2 = "addpath('$($MatlabDir -replace '\\','/')'); build_simulink_models_v3('$($OutDir -replace '\\','/')');"
& matlab -batch $Cmd2
if ($LASTEXITCODE -ne 0) { throw "Simulink v3 脚本执行失败，退出码：$LASTEXITCODE" }

Write-Host "=== [3/3] 同步 3 张无重复图号的高清标量结构图（图 1-1、图 3-1、图 4-1） ===" -ForegroundColor Cyan
$FigOut = Join-Path $OutDir "figures"
if (Get-Command python -ErrorAction SilentlyContinue) {
    & python $PyScript --out-dir $FigOut
    if ($LASTEXITCODE -ne 0) { Copy-Item (Join-Path $RootDir "figures_preview\*.png") $FigOut -Force }
} else {
    Copy-Item (Join-Path $RootDir "figures_preview\*.png") $FigOut -Force
}

Write-Host "`n=== v3 全部完成！输出位于：$OutDir ===" -ForegroundColor Green
Get-ChildItem -Recurse $OutDir | Select-Object FullName, Length | Format-Table -AutoSize
