#!/bin/bash

set -e

# 设置项目根目录为当前脚本所在目录的上一级
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="${PROJECT_DIR}"
echo "${PYTHONPATH}"

# 优先使用本机 raspi 环境；也可以通过 PYTHON_BIN=/path/to/python 覆盖
PYTHON_BIN="${PYTHON_BIN:-/home/dongyurong/miniconda3/envs/raspi/bin/python}"

# 设置 python script 工作目录
cd "${PROJECT_DIR}"

# 运行视觉文件
sudo -E "${PYTHON_BIN}" proj/main.py
cd -
