# source 此文件；依赖仅存在项目中，不修改 /opt/ros 或系统软件包。
_lite3_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/galactic/setup.bash
export CMAKE_PREFIX_PATH="${_lite3_root}/dependencies/rootfs/opt/ros/galactic:${_lite3_root}/dependencies/rootfs/usr:${CMAKE_PREFIX_PATH:-}"
export AMENT_PREFIX_PATH="${_lite3_root}/dependencies/rootfs/opt/ros/galactic:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="${_lite3_root}/dependencies/rootfs/opt/ros/galactic/lib:${_lite3_root}/dependencies/rootfs/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="${_lite3_root}/dependencies/rootfs/opt/ros/galactic/lib/python3.8/site-packages:${PYTHONPATH:-}"
if [[ -f "${_lite3_root}/map_tools_ws/install/setup.bash" ]]; then
    source "${_lite3_root}/map_tools_ws/install/setup.bash"
fi
unset _lite3_root
