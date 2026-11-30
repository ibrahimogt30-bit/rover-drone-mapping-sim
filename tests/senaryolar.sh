#!/usr/bin/env bash
# Senaryoları sırayla koşar: batarya, bekleyen rover, ulaşılamaz hedef
cd "$(dirname "$0")/.." || exit 1
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; export PYTHONPATH=$PWD:$PYTHONPATH
kos() { echo "=== $1"; shift; local hx=$1 hy=$2; shift 2
  setsid ./baslat.sh --penceresiz --arayuzsuz "$@" > run/baslat.log 2>&1 & local p=$!; sleep 14
  timeout 620 .venv/bin/python -u tests/gorev_kos.py $hx $hy 600
  timeout 20 .venv/bin/python tests/harita_yukseklik.py
  grep -iE "kayması" run/algi.log | tail -2
  grep -iE 'traceback|Şarj|iptal' -A3 run/algi.log run/gorev.log run/rover_dugumu.log | tail -8
  kill -INT $p 2>/dev/null || true; kill -TERM $p; wait $p; sleep 3; }
kos "düşük batarya" 22 22 --batarya 1000
kos "bekleyen rover" -8 20 --bekle

kos "hedef dik tümsekte" 6 -3
