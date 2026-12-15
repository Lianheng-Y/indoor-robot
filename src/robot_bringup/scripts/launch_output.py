"""Compact the terminal output of build.sh without changing ROS log files."""

import re
import signal
import sys


def compact_lines(lines):
    reported_ports = set()
    stopping = False
    for raw in lines:
        line = re.sub(r"\x1b\[[0-9;]*m", "", raw.rstrip("\r\n"))
        # ROS already includes the logger name, so omit the process and timestamp.
        line = re.sub(r"^\[[^]]+\] (\[\w+\]) \[\d+\.\d+\] ", r"\1 ", line)
        if line.startswith("[INFO] "):
            if line.startswith(("[INFO] [task_manager]: Task status: ",
                                "[INFO] [goal_relay]: Relayed goal ")) and not line.endswith(": idle"):
                yield line
            continue
        port = re.search(r"Failed init_port (fastdds_port\d+): open_and_lock_file failed", line)
        if port:
            if port[1] in reported_ports:
                continue
            reported_ports.add(port[1])
            yield f"[ERROR] Fast DDS 共享内存端口 {port[1]} 打开或加锁失败（同一端口仅提示一次）"
            continue
        if "[launch]: user interrupted with ctrl-c (SIGINT)" in line:
            stopping = True
            yield "[停止] 正在关闭仿真..."
            continue
        if line.startswith("[ERROR]") and "process has died [pid " in line and ", cmd " in line:
            if stopping and ", exit code -2," in line:
                continue
            line = line.partition(", cmd ")[0] + "]"
        yield re.sub(r"^\[startup_status\.py-\d+\] ", "", line)


if __name__ == "__main__":
    # Keep reading shutdown diagnostics after the terminal sends Ctrl+C.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    for message in compact_lines(sys.stdin):
        print(message)
