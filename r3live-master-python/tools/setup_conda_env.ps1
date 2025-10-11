Param(
    [string]$EnvName = "mytest"
)

Write-Host "Activating conda env: $EnvName" -ForegroundColor Cyan
conda activate $EnvName
if ($LASTEXITCODE -ne 0) {
  Write-Warning "conda activate 失败，请手动确保已激活虚拟环境。"
}

Write-Host "Installing pybind11 (conda-forge)" -ForegroundColor Cyan
conda install -y -c conda-forge pybind11 || pip install pybind11

Write-Host "Done. You can now build r3live_core or copy a prebuilt one." -ForegroundColor Green

