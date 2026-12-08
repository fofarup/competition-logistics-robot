#!/usr/bin/env bash
# 安装并启用 new_gc 开机服务。只启用下次开机自启，不在安装时立即跑车。
set -euo pipefail

project_dir="/home/nano/workspace/new_gc"
unit_source="${project_dir}/tools/new-gc.service"
unit_target="/etc/systemd/system/new-gc.service"

if [[ ! -f "${unit_source}" || ! -x "${project_dir}/.venv/bin/python" ]]; then
    echo "new_gc 项目或独立Python环境不完整: ${project_dir}" >&2
    exit 1
fi

sudo install -m 0644 "${unit_source}" "${unit_target}"
sudo systemctl daemon-reload
sudo systemctl enable new-gc.service

echo "已启用 new-gc.service；下次开机会自动等待硬件并运行 main.py。"
echo "当前不会立即启动，避免安装时意外发送实车动作。"
echo "查看日志: journalctl -u new-gc.service -f"
