#!/usr/bin/env bash
# 重启 dashboard：确保旧进程真的退出了，再启动新的（-u 让日志不缓冲）。
P=/home/andrew/miniforge3/envs/xlerobot/bin
cd /home/andrew/robotics/XLeRobot-bringup || exit 1

pkill -f 'dashboard/server\.py' 2>/dev/null
for _ in $(seq 1 12); do
  pgrep -f 'dashboard/server\.py' >/dev/null || break
  sleep 0.5
done
if pgrep -f 'dashboard/server\.py' >/dev/null; then
  echo "旧进程未退出，强制结束"
  pkill -9 -f 'dashboard/server\.py' 2>/dev/null
  sleep 1
fi

# 不写死串口：服务端会用 /dev/xlerobot_a、_b 自动识别。
nohup "$P/python" -u dashboard/server.py --host 0.0.0.0 --port 8090 \
  "$@" > "$HOME/dash.log" 2>&1 &

for _ in $(seq 1 25); do
  sleep 1
  code=$(curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:8090/ 2>/dev/null)
  [ "$code" = "200" ] && break
done

echo -n "HTTP: "; curl -s -o /dev/null -w '%{http_code}\n' http://127.0.0.1:8090/
echo -n "进程数: "; pgrep -cf 'dashboard/server\.py'
echo "=== 启动日志（前 12 行）==="
head -12 "$HOME/dash.log"
