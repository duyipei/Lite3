#!/usr/bin/env python3
"""File and launch selection for the installed factory stack; no ROS control API."""

import argparse
import ast
import copy
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys

import yaml


FACTORY_ROOT = Path("/home/ysc/lite_cog_ros2")
PROJECT_ROOT = Path(__file__).resolve().parents[1]
BUSY_PROGRAMS = {
    "run_mapping_online", "run_mapping_offline", "my_octomap",
    "hdl_localization_composition", "controller_server", "planner_server",
    "bt_navigator", "recoveries_server", "waypoint_follower", "task.py",
    "patrol_runner", "patrol_runner.py", "velocity_gate", "velocity_gate.py",
}


def validate_name(name):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", name):
        raise ValueError("地图名称只能包含字母、数字、下划线和短横线，长度为1～64")
    return name


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def map_fingerprint(directory):
    return {
        p.name: {"sha256": sha256(p), "symlink": p.is_symlink()}
        for p in sorted(Path(directory).iterdir())
        if p.is_file() and p.suffix.lower() in {".pcd", ".pgm", ".yaml"}
    }


def busy_processes():
    found = []
    for directory in Path("/proc").iterdir():
        if not directory.name.isdigit():
            continue
        try:
            args = [
                value.decode(errors="replace")
                for value in (directory / "cmdline").read_bytes().split(bytes([0]))
                if value
            ]
        except OSError:
            continue
        if any(Path(arg).name.lower() in BUSY_PROGRAMS for arg in args):
            found.append({"pid": int(directory.name), "args": args})
    return found


def require_idle(probe=busy_processes):
    found = probe()
    if found:
        raise RuntimeError("已有建图/导航进程，请先正常退出：" + json.dumps(found))


def write_record(path, record):
    temporary = path.with_suffix(".tmp")
    with temporary.open("w") as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


class SessionLock:
    def __init__(self, project):
        path = Path(project) / "results" / ".factory_named_maps.lock"
        path.parent.mkdir(parents=True, exist_ok=True)
        self.stream = path.open("a")

    def __enter__(self):
        try:
            fcntl.flock(self.stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.stream.close()
            raise RuntimeError("另一个命名建图/导航入口正在运行")
        return self

    def __exit__(self, *unused):
        self.stream.close()


def new_job(project, operation, name):
    tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = Path(project) / "results" / ("factory_named_%s_%s_%s_%s" % (
        operation, name, tag, os.getpid()))
    path.mkdir(parents=True, exist_ok=False)
    (path / "COLCON_IGNORE").write_text("")
    (path / "Log").mkdir()
    return path


def factory_command(factory, operation, launch_file=None):
    if operation == "mapping":
        setup = Path(factory) / "slam/install/setup.bash"
        command = (["ros2", "launch", "--noninteractive", str(launch_file)] if launch_file else
                   ["ros2", "launch", "--noninteractive", "faster_lio", "mapping_c16.launch.py"])
        sources = [Path("/opt/ros/foxy/setup.bash"), setup]
    else:
        sources = [
            Path("/opt/ros/foxy/setup.bash"),
            Path(factory) / "navigation2-foxy/install/setup.bash",
            Path(factory) / "nav/install/setup.bash",
        ]
        command = ["ros2", "launch", "--noninteractive", str(launch_file)]
    for source in sources:
        if not source.is_file():
            raise FileNotFoundError("请在Jetson执行；原厂环境不存在：" + str(source))
    shell = "\n".join("source " + shlex.quote(str(p)) for p in sources)
    shell += "\nexport ROS_DOMAIN_ID=0\nexport RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n"
    return ["bash", "-c", shell + "exec " + shlex.join(command)]


def run_native(command, job):
    """Forward stop requests; never restore the map directory while a writer lives."""
    # The child owns a new session, so terminal Ctrl+C reaches this wrapper only.
    # Foxy launch must be noninteractive to relay our SIGINT to its children;
    # interactive launch assumes the terminal already signaled those children.
    env = dict(os.environ, ROS_LOG_DIR=str(job / "ros_logs"))
    interrupted = [False]
    with (job / "console.log").open("w", buffering=1) as log:
        process = subprocess.Popen(
            command, cwd=str(job), env=env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, bufsize=1, start_new_session=True)

        def stop_request(signum, frame):
            interrupted[0] = True
            if process.poll() is None:
                process.send_signal(signal.SIGINT)

        previous = {
            sig: signal.signal(sig, stop_request)
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        }
        try:
            for line in process.stdout:
                log.write(line)
                try:
                    print(line, end="", flush=True)
                except (BrokenPipeError, OSError):
                    pass
            code = process.wait()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait()
    return code, interrupted[0]


def validate_pcd(path, strict=False):
    header = {}
    with Path(path).open("rb") as stream:
        for unused in range(50):
            line = stream.readline(4096)
            if not line:
                break
            words = line.decode("ascii").strip().split()
            if words and not words[0].startswith("#"):
                header[words[0]] = words[1:]
            if words[:1] == ["DATA"]:
                offset = stream.tell()
                break
        else:
            raise ValueError("PCD头过长")
    points = int(header.get("POINTS", ["0"])[0])
    fields = header.get("FIELDS", [])
    if points <= 0 or not {"x", "y", "z"}.issubset(fields):
        raise ValueError("PCD为空或缺少XYZ字段")
    if header.get("DATA") != ["binary"]:
        raise ValueError("命名入口仅验收原厂当前使用的binary PCD格式")
    counts = list(map(int, header.get("COUNT", ["1"] * len(fields))))
    sizes = list(map(int, header["SIZE"]))
    if len(counts) != len(fields) or len(sizes) != len(fields):
        raise ValueError("PCD字段长度不一致")
    minimum = offset + points * sum(size * count for size, count in zip(sizes,counts))
    if Path(path).stat().st_size < minimum:
        raise ValueError("PCD数据未保存完整")
    if strict:
        width, height = int(header['WIDTH'][0]), int(header['HEIGHT'][0])
        if (width <= 0 or height <= 0 or width * height != points or min(counts + sizes) <= 0
                or len(header['TYPE']) != len(fields) or len(set(fields)) != len(fields)
                or any((header['TYPE'][i], sizes[i], counts[i]) != ('F',4,1)
                       for i,k in enumerate(fields) if k in ('x','y','z'))):
            raise ValueError('PCD尺寸或字段异常')
        if Path(path).stat().st_size != minimum:
            raise ValueError("PCD 数据长度异常")
    return points


def capture_named_map(factory, project, name, command, probe=busy_processes,
                      runner=run_native):
    validate_name(name)
    require_idle(probe)
    active = Path(factory) / "system/map"
    if not active.is_dir():
        raise FileNotFoundError("原厂map目录不存在")
    job = new_job(project, "mapping", name)
    hold = active.parent / ("map_hold_" + job.name)
    captured = active.parent / ("map_capture_" + job.name)
    if os.path.lexists(hold) or os.path.lexists(captured):
        raise FileExistsError("隔离目录已存在，拒绝覆盖")
    before = map_fingerprint(active)
    record = {
        "name": name, "operation": "mapping", "phase": "prepared",
        "active_directory": str(active), "original_directory_backup": str(hold),
        "capture_directory": str(captured), "original_maps": before,
        "pcd_output": str(job / (name + ".pcd")),
        "note": "只采集PCD；PGM/YAML在虚拟机转换后另行同步，不替换现有地图",
    }
    manifest = job / "manifest.json"
    write_record(manifest, record)
    moved = False
    try:
        require_idle(probe)
        active.rename(hold)
        moved = True
        record["phase"] = "original_directory_protected"
        write_record(manifest, record)
        active.mkdir()
        record["phase"] = "capturing"
        write_record(manifest, record)
        code, interrupted = runner(command, job)
        record.update(returncode=code, operator_stopped=interrupted)
    finally:
        if moved:
            remaining = probe()
            if remaining:
                record.update(phase="restore_deferred_processes_alive",
                              remaining_processes=remaining)
                write_record(manifest, record)
                raise RuntimeError(
                    "仍有建图/导航进程，未恢复旧目录以防迟到写入覆盖旧图；"
                    "旧图仍保存在 " + str(hold) + "；恢复记录：" + str(manifest))
            if os.path.lexists(active):
                active.rename(captured)
            hold.rename(active)
            if map_fingerprint(active) != before:
                record["phase"] = "restored_verification_failed"
                write_record(manifest, record)
                raise RuntimeError("原地图恢复校验失败：" + str(manifest))
            record["phase"] = "original_directory_restored"
            write_record(manifest, record)
    source = captured / "lite3.pcd"
    try:
        if record["returncode"] != 0 and not record["operator_stopped"]:
            raise RuntimeError("原厂建图程序异常退出，保留原始输出供检查")
        if not source.is_file():
            raise RuntimeError(
                "本次建图没有生成PCD；旧地图已恢复。请检查原厂建图是否正常退出并执行保存，日志："
                + str(job / "console.log"))
        points = validate_pcd(source)
        destination = job / (name + ".pcd")
        shutil.copy2(source, destination)
        if sha256(source) != sha256(destination):
            raise RuntimeError("命名PCD复制校验失败")
        record.update(phase="complete", points=points,
                      pcd_sha256=sha256(destination), originals_unchanged=True)
    except Exception as error:
        record.update(phase="capture_not_accepted", error=str(error))
        write_record(manifest, record)
        raise
    write_record(manifest, record)
    print("PCD_SAVED=" + str(destination), flush=True)
    return record, job


def map_file_paths(factory, name):
    validate_name(name)
    directory = Path(factory) / "system/map"
    files = {suffix: directory / (name + "." + suffix) for suffix in ("pcd", "pgm", "yaml")}
    published = directory / name
    if any(os.path.lexists(path) for path in files.values()) or not os.path.lexists(published):
        return files
    if published.is_symlink() or not published.is_dir():
        raise ValueError("机载独立地图目录异常：" + str(published))
    return {suffix: published / path.name for suffix, path in files.items()}


def validate_named_files(factory, name):
    files = map_file_paths(factory, name)
    for path in files.values():
        if not path.is_file() or path.stat().st_size == 0:
            raise FileNotFoundError("地图三件套缺失：" + str(path))
    data = yaml.safe_load(files["yaml"].read_text())
    image = Path(data["image"])
    if not image.is_absolute():
        image = files["yaml"].parent / image
    if image.resolve() != files["pgm"].resolve():
        raise ValueError("YAML图像引用与所选地图名称不一致")
    if not math.isfinite(float(data["resolution"])) or data["resolution"] <= 0:
        raise ValueError("地图分辨率非法")
    if len(data["origin"]) != 3 or not all(
            math.isfinite(float(value)) for value in data["origin"]):
        raise ValueError("地图原点非法")
    validate_pcd(files["pcd"])
    return files


def rewrite_navigation_launch(source, pcd, map_yaml):
    """Change only the PCD path, debug map path and included Nav2 map argument."""
    tree = ast.parse(source)
    functions = [node for node in tree.body
                 if isinstance(node, ast.FunctionDef) and node.name == "launch_nav2"]
    if len(functions) != 1:
        raise ValueError("原厂launch结构变化，需重新审查")
    calls = [node for node in ast.walk(functions[0])
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
             and node.func.id == "IncludeLaunchDescription"]
    if len(calls) != 1 or len(calls[0].args) != 1 or calls[0].keywords:
        raise ValueError("原厂Nav2 include结构变化，拒绝猜测修改")
    old_pcds = {node.value for node in ast.walk(tree)
                if isinstance(node, ast.Constant) and isinstance(node.value, str)
                and node.value.endswith("/system/map/lite3.pcd")}
    if len(old_pcds) != 1:
        raise ValueError("未找到唯一原厂PCD路径")
    old_pcd = old_pcds.pop()
    old_yaml = str(Path(old_pcd).with_suffix(".yaml"))
    arg = calls[0].args[0]
    lines = source.splitlines(keepends=True)
    offset = sum(len(line) for line in lines[:arg.end_lineno - 1]) + arg.end_col_offset
    extra = ",\n        launch_arguments={'map_file': " + repr(str(map_yaml)) + "}.items()"
    modified = source[:offset] + extra + source[offset:]
    modified = modified.replace(old_pcd, str(pcd)).replace(old_yaml, str(map_yaml))
    compiled = ast.parse(modified)
    normalized = copy.deepcopy(compiled)
    for node in ast.walk(normalized):
        if isinstance(node, ast.Constant):
            if node.value == str(pcd):
                node.value = old_pcd
            elif node.value == str(map_yaml):
                node.value = old_yaml
        elif isinstance(node, ast.Call) and isinstance(node.func, ast.Name):
            if node.func.id == "IncludeLaunchDescription":
                node.keywords = [key for key in node.keywords
                                 if key.arg != "launch_arguments"]
    if ast.dump(normalized) != ast.dump(tree):
        raise ValueError("路径以外的原厂launch内容发生变化")
    compile(modified, "<factory-named-navigation>", "exec")
    return modified


def source_span(source, node):
    """AST columns count UTF-8 bytes, including in files containing Chinese."""
    lines = source.encode("utf-8").splitlines(keepends=True)
    return (sum(map(len, lines[:node.lineno - 1])) + node.col_offset,
            sum(map(len, lines[:node.end_lineno - 1])) + node.end_col_offset)


def headless_nav2_launch(source):
    """Remove only the installed factory launch's two RViz startup statements."""
    tree = ast.parse(source)
    functions = {node.name: node for node in tree.body
                 if isinstance(node, ast.FunctionDef)}
    generate = functions.get("generate_launch_description")
    rviz_function = functions.get("launch_rviz2")
    if generate is None or rviz_function is None:
        raise ValueError("原厂Nav2 RViz入口变化，拒绝猜测修改")
    nodes = [node for node in ast.walk(rviz_function)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
             and node.func.id == "Node"]
    if len(nodes) != 1 or not any(
            key.arg == "package" and isinstance(key.value, ast.Constant)
            and key.value.value == "rviz2" for key in nodes[0].keywords):
        raise ValueError("原厂RViz节点结构变化")
    selected = []
    for statement in generate.body:
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and isinstance(statement.targets[0], ast.Name)
                and statement.targets[0].id == "rviz2"
                and isinstance(statement.value, ast.Call)
                and isinstance(statement.value.func, ast.Name)
                and statement.value.func.id == "launch_rviz2"
                and not statement.value.args and not statement.value.keywords):
            selected.append(statement)
        elif (isinstance(statement, ast.Expr)
              and isinstance(statement.value, ast.Call)
              and isinstance(statement.value.func, ast.Attribute)
              and isinstance(statement.value.func.value, ast.Name)
              and statement.value.func.value.id == "ld"
              and statement.value.func.attr == "add_action"
              and len(statement.value.args) == 1
              and isinstance(statement.value.args[0], ast.Name)
              and statement.value.args[0].id == "rviz2"
              and not statement.value.keywords):
            selected.append(statement)
    if len(selected) != 2:
        raise ValueError("原厂RViz添加方式变化，未删除任何导航动作")
    expected = copy.deepcopy(tree)
    expected_function = next(node for node in expected.body
                             if isinstance(node, ast.FunctionDef)
                             and node.name == "generate_launch_description")
    removed_lines = {node.lineno for node in selected}
    expected_function.body = [node for node in expected_function.body
                              if node.lineno not in removed_lines]
    result = source.encode("utf-8")
    for start, end in sorted((source_span(source, node) for node in selected),
                             reverse=True):
        result = result[:start] + b"pass  # RViz runs on the development VM" + result[end:]
    # Drop the replacement pass statements before comparing every other action.
    modified = result.decode("utf-8")
    actual = ast.parse(modified)
    actual_function = next(node for node in actual.body
                           if isinstance(node, ast.FunctionDef)
                           and node.name == "generate_launch_description")
    actual_function.body = [node for node in actual_function.body
                            if node.lineno not in removed_lines]
    if ast.dump(actual) != ast.dump(expected):
        raise ValueError("RViz以外的原厂Nav2动作发生变化")
    compile(modified, "<factory-headless-nav2>", "exec")
    return modified


def redirect_nav2_launch(source, launch_file):
    """Select the RViz-free copy without changing any NDT or Nav2 parameters."""
    tree = ast.parse(source)
    functions = [node for node in tree.body
                 if isinstance(node, ast.FunctionDef) and node.name == "launch_nav2"]
    if len(functions) != 1:
        raise ValueError("原厂Nav2 include入口变化")
    calls = [node for node in ast.walk(functions[0])
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
             and node.func.id == "PythonLaunchDescriptionSource"]
    if len(calls) != 1 or len(calls[0].args) != 1 or calls[0].keywords:
        raise ValueError("原厂Nav2 launch source结构变化")
    argument = calls[0].args[0]
    strings = {node.value for node in ast.walk(argument)
               if isinstance(node, ast.Constant) and isinstance(node.value, str)}
    if not {"dr_nav2", "dr_nav2.launch.py"}.issubset(strings):
        raise ValueError("原厂Nav2 source不是已审查的dr_nav2入口")
    start, end = source_span(source, argument)
    encoded = source.encode("utf-8")
    modified = (encoded[:start] + repr(str(launch_file)).encode("utf-8")
                + encoded[end:]).decode("utf-8")
    expected = copy.deepcopy(tree)
    function = next(node for node in expected.body
                    if isinstance(node, ast.FunctionDef) and node.name == "launch_nav2")
    call = next(node for node in ast.walk(function)
                if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == "PythonLaunchDescriptionSource")
    call.args = [ast.Constant(value=str(launch_file), kind=None)]
    if ast.dump(ast.parse(modified)) != ast.dump(expected):
        raise ValueError("Nav2 source路径以外的内容发生变化")
    return modified


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("mapping", "navigation"))
    parser.add_argument("map_name", help="例如 lite3_indoor 或 lite3_outdoor")
    parser.add_argument("--check", action="store_true",
                        help="只核对和生成启动文件，不启动ROS进程，不移动地图")
    parser.add_argument("--rviz", choices=("jetson", "local"), default="jetson",
                        help="local: Jetson只运行原厂导航，RViz在虚拟机独立启动")
    args = parser.parse_args()
    if args.operation == "mapping" and args.rviz != "jetson":
        parser.error("--rviz local仅用于导航；不改变原厂建图入口")
    validate_name(args.map_name)
    with SessionLock(PROJECT_ROOT):
        require_idle()
        if args.operation == "mapping":
            command = factory_command(FACTORY_ROOT, "mapping")
            if not (FACTORY_ROOT / "system/map").is_dir():
                raise FileNotFoundError("原厂map目录不存在")
            if args.check:
                print(json.dumps({"operation": "mapping", "name": args.map_name,
                                  "command": command, "started": False},
                                 ensure_ascii=False, indent=2))
                return
            capture_named_map(FACTORY_ROOT, PROJECT_ROOT, args.map_name, command)
        else:
            files = validate_named_files(FACTORY_ROOT, args.map_name)
            original = FACTORY_ROOT / (
                "nav/install/hdl_localization/share/hdl_localization/launch/"
                "lite_localization.launch.py")
            launch = rewrite_navigation_launch(
                original.read_text(), files["pcd"], files["yaml"])
            job = new_job(PROJECT_ROOT, "navigation", args.map_name)
            rviz_record = {"rviz_location": args.rviz}
            if args.rviz == "local":
                nav2_original = FACTORY_ROOT / (
                    "nav/install/dr_nav2/share/dr_nav2/launch/dr_nav2.launch.py")
                nav2_generated = job / "native_nav2_headless.launch.py"
                nav2_generated.write_text(headless_nav2_launch(nav2_original.read_text()))
                launch = redirect_nav2_launch(launch, nav2_generated)
                rviz_record.update(factory_nav2_launch_sha256=sha256(nav2_original),
                                   headless_nav2_launch=str(nav2_generated))
            generated = job / "native_named.launch.py"
            generated.write_text(launch)
            command = factory_command(FACTORY_ROOT, "navigation", generated)
            write_record(job / "manifest.json", {
                "operation": "navigation", "name": args.map_name,
                "factory_launch_sha256": sha256(original),
                "files": {suffix: {"path": str(path), "sha256": sha256(path)}
                          for suffix, path in files.items()},
                "generated_launch": str(generated), "check_only": args.check,
                "default_lite3_files_changed": False,
                **rviz_record,
            })
            print("MAP_NAME=" + args.map_name, flush=True)
            print("PCD=" + str(files["pcd"]), flush=True)
            print("YAML=" + str(files["yaml"]), flush=True)
            print("RVIZ=" + ("LOCAL_VM" if args.rviz == "local" else "JETSON"), flush=True)
            if args.check:
                print("CHECK_ONLY: 未启动导航；" + str(job))
                return
            require_idle()
            code, unused = run_native(command, job)
            raise SystemExit(code)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print("ERROR: " + str(error), file=sys.stderr)
        raise SystemExit(1)
