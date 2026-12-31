# SO-101 Windows 环境一键搭建（PowerShell 5.1+）
# 用法：在本目录打开 PowerShell，执行  .\setup.ps1
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
# 可通过环境变量 SO101_PYTHON / SO101_UV 指定路径，否则从 PATH 自动查找
$python = if ($env:SO101_PYTHON) { $env:SO101_PYTHON } else { (Get-Command python -ErrorAction SilentlyContinue).Source }
$uv = if ($env:SO101_UV) { $env:SO101_UV } else { (Get-Command uv -ErrorAction SilentlyContinue).Source }

if (-not $python) { throw "未找到 Python 3.10+，请先安装：https://www.python.org/downloads/" }
if (-not $uv) { throw "未找到 uv，请先安装：irm https://astral.sh/uv/install.ps1 | iex" }

& $uv venv (Join-Path $root ".venv") --python $python
& $uv pip install --python (Join-Path $root ".venv\Scripts\python.exe") -r (Join-Path $root "requirements.txt")
& (Join-Path $root ".venv\Scripts\python.exe") (Join-Path $root "so101.py") find-port
