#!/usr/bin/env bash
# 停掉手动启动的 dashboard（pkill 模式放在脚本里，避免匹配到调用它的 shell 自身）
pkill -f 'dashboard/server\.py' 2>/dev/null
for _ in $(seq 1 10); do
  pgrep -f 'dashboard/server\.py' >/dev/null || break
  sleep 0.5
done
pgrep -f 'dashboard/server\.py' >/dev/null && { pkill -9 -f 'dashboard/server\.py'; sleep 1; }
echo -n "remaining: "; pgrep -cf 'dashboard/server\.py' || echo 0
