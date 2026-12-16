#!/usr/bin/env bash
# Explicit one-time setup. Does not start/stop the master, sensor, or robot.
set -euo pipefail
if [[ ${1:-} == --help ]]; then
  echo 'Usage: sudo bash configure_pdo_access.sh USER [MASTER=0]'
  echo 'Creates a device group, a persistent udev rule, and per-user rtprio/memlock limits.'
  echo 'Backs up existing configuration files; a new login is required.'
  exit 0
fi
if [[ $(id -u) != 0 ]]; then echo '此一次性配置需要 sudo；日常启动入口不用 sudo。' >&2; exit 1; fi
force_user=${1:-${SUDO_USER:-}}
force_master=${2:-0}
if [[ ! "$force_user" =~ ^[a-z_][a-z0-9_-]*$ || "$force_user" == root ]]; then
  echo '请明确指定普通登录用户，例如 ymzz。' >&2; exit 1
fi
if [[ ! "$force_master" =~ ^[0-9]{1,5}$ ]] || (( 10#$force_master > 65535 )); then
  echo 'MASTER 必须是 0..65535 的整数。' >&2; exit 1
fi
force_master=$((10#$force_master))
getent passwd "$force_user" >/dev/null
force_group=kl6e-ethercat
getent group "$force_group" >/dev/null || groupadd --system "$force_group"
usermod -a -G "$force_group" "$force_user"
force_rule="/etc/udev/rules.d/99-kl6e-master-${force_master}.rules"
force_limits="/etc/security/limits.d/95-kl6e-${force_user}.conf"
force_backup_suffix="$(date +%Y%m%d_%H%M%S)_$$"
for force_path in "$force_rule" "$force_limits"; do
  if [[ -e "$force_path" ]]; then cp -a -- "$force_path" "${force_path}.before_${force_backup_suffix}"; fi
done
mkdir -p /etc/udev/rules.d /etc/security/limits.d
printf 'KERNEL=="EtherCAT%s", GROUP="%s", MODE="0660"\n' "$force_master" "$force_group" > "$force_rule"
printf '%s - rtprio 50\n%s - memlock unlimited\n' "$force_user" "$force_user" > "$force_limits"
chmod 0644 "$force_rule" "$force_limits"
if command -v udevadm >/dev/null; then udevadm control --reload-rules; fi
force_device="/dev/EtherCAT${force_master}"
if [[ -c "$force_device" ]]; then chgrp "$force_group" "$force_device"; chmod 0660 "$force_device"; fi
echo "已配置 ${force_user} 的设备访问、rtprio=50 和 memlock 额度。"
echo '请在合适时机退出桌面会话并重新登录后，再以普通用户启动统一入口。'
echo "配置文件：${force_rule} 和 ${force_limits}；未操作主站服务或机器人。"
