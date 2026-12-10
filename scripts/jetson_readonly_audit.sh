#!/usr/bin/env bash
# 通过 SSH 的标准输入运行；不在 Jetson 上创建文件、不启动业务服务。
set -u
section() { printf '\n### %s\n' "$1"; }
section identity
date -Is
uname -a
cat /etc/os-release
hostname
id
if [ -r /proc/device-tree/model ]; then tr '\0' '\n' < /proc/device-tree/model; fi
section disk
df -hT
findmnt -rn -o TARGET,SOURCE,FSTYPE
section processes
ps -eo user,pid,ppid,lstart,args --sort=pid
section listening
ss -lntup
section system_services
systemctl list-units --type=service --all --no-pager
systemctl list-unit-files --type=service --no-pager
section user_services
systemctl --user list-units --type=service --all --no-pager
systemctl --user list-unit-files --type=service --no-pager
section ros_environment
printf 'ROS_DISTRO=%s\nROS_DOMAIN_ID=%s\nRMW_IMPLEMENTATION=%s\nAMENT_PREFIX_PATH=%s\nCOLCON_PREFIX_PATH=%s\n' "${ROS_DISTRO-}" "${ROS_DOMAIN_ID-}" "${RMW_IMPLEMENTATION-}" "${AMENT_PREFIX_PATH-}" "${COLCON_PREFIX_PATH-}"
ls -ld /opt/ros/* /home/* /opt/* /srv/* /var/www/* 2>/dev/null
section serial_metadata_only
ls -l /dev/serial/by-id /dev/serial/by-path /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
# 不打开串口，不运行 stty，不调用客户端。
section file_inventory
# 输出元数据，不打印源码、密码或历史命令；详细证据仍只保存于私密目录。
timeout 90 find /home /opt /usr/local /srv /var/www /etc/systemd/system /etc/udev/rules.d /var/log \
  \( -type d \( -name .git -o -name node_modules -o -name __pycache__ -o -name .cache \) -prune \) -o \
  \( -type f \( -name '*.py' -o -name '*.sh' -o -name '*.service' -o -name '*.yaml' -o -name '*.yml' -o -name '*.pcd' -o -name '*.pgm' -o -name '*.png' -o -name '*.rviz' -o -name '*.launch*' -o -name '*.cc' -o -name '*.cpp' -o -name '*.hpp' -o -name 'package.xml' -o -name 'package.json' -o -name '*lock*' -o -name '*requirements*' -o -name 'CMakeLists.txt' -o -name '*.vue' -o -name '*.tsx' -o -name '*.jsx' -o -name '*.html' -o -name '*.js' -o -name '*.json' -o -name '*.toml' -o -name '*.zip' -o -name '*.tar*' -o -name '*.log' -o -name '*.bak' -o -name '.bash_history' -o -name '.bashrc' -o -name '.profile' \) \
  -printf '%T@\t%s\t%p\n' \) 2>/dev/null
section complete
