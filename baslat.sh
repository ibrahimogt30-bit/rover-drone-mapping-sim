#!/usr/bin/env bash
# İKA + İHA simülasyonu. Kullanım: ./baslat.sh [--penceresiz] [--arayuzsuz] [--batarya mAh] [--bekle] [--sitlsiz]
# Ctrl+C her şeyi kapatır.
K="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; cd "$K" || exit 1
PENCERE=1 ARAYUZ=1 BAT=8000 ROVER_BEKLE=0 SITL=1
while [ $# -gt 0 ]; do case "$1" in
  --penceresiz) PENCERE=0;; --arayuzsuz) ARAYUZ=0;; --batarya) BAT="$2"; shift;;
  --bekle) ROVER_BEKLE=1;; --sitlsiz) SITL=0;; *) echo "Bilinmeyen seçenek: $1"; exit 2;; esac; shift; done
if ss -lun | grep -qE ':(9002|9012|14561|14562) '; then echo "Başka bir simülasyon açık. Önce onu kapat."; exit 1; fi
source /opt/ros/jazzy/setup.bash
export GZ_VERSION=harmonic ROVER_BEKLE
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST      # Wi-Fi kesilse de simülasyon takılmasın
export GZ_SIM_RESOURCE_PATH="$K/models:$HOME/ardupilot_gazebo/models" GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build"
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
PY="$K/.venv/bin/python"; R="$K/run"; mkdir -p "$R/dron" "$R/rover"
PIDLER=()
# Her parça kendi oturumunda açılır; gz kendi süreç grubunu kurduğundan oturumla kapatılır.
kapat() { trap - EXIT INT TERM; for p in "${PIDLER[@]}"; do pkill -TERM -s "$p" 2>/dev/null; done; sleep 2
          for p in "${PIDLER[@]}"; do pkill -KILL -s "$p" 2>/dev/null; done; }
trap kapat EXIT; trap 'exit 0' INT TERM
ac() { local log="$1"; shift; setsid "$@" >"$R/$log" 2>&1 </dev/null & PIDLER+=($!); }

for f in ika_iha/dunya_uret.py ika_iha/gorsel.py ika_iha/ayar.py; do      # kaynak değiştiyse dünyayı yenile
  [ worlds/arazi.sdf -nt $f ] || { "$PY" -m ika_iha.dunya_uret || exit 1; break; }
done
if [ $PENCERE = 1 ]; then ac gz.log gz sim -r -v2 worlds/arazi.sdf; else ac gz.log gz sim -s -r -v2 --headless-rendering worlds/arazi.sdf; fi
for _ in $(seq 60); do ss -lun | grep -q ':9012 ' && break; sleep 1; done
ss -lun | grep -q ':9012 ' || { tail "$R/gz.log"; echo "Gazebo açılmadı"; exit 1; }

EV="$("$PY" -c 'from ika_iha import ayar as a; print(f"{a.ENLEM0},{a.BOYLAM0},{a.YUKSEKLIK0},0")')"
AP="$HOME/ardupilot"; DP="$AP/Tools/autotest/default_params"
printf "BATT_CAPACITY %s\n" "$BAT" > "$R/batarya.parm"
mkdir -p "$R/dron/scripts"; cp scripts/*.lua "$R/dron/scripts/"
(cd "$R/dron"; exec setsid "$AP/build/sitl/bin/arducopter" -w --model JSON --home "$EV" -I0 --sysid 1 \
  --defaults "$DP/copter.parm,$K/params/dron.parm,$R/batarya.parm" \
  --serial0 udpclient:127.0.0.1:14561 --serial1 udpclient:127.0.0.1:14550 \
  --serial2 udpclient:127.0.0.1:14571) >"$R/dron.log" 2>&1 </dev/null & PIDLER+=($!)
(cd "$R/rover"; exec setsid "$AP/build/sitl/bin/ardurover" -w --model JSON --home "$EV" -I1 --sysid 2 \
  --defaults "$DP/rover.parm,$K/params/rover.parm" \
  --serial0 udpclient:127.0.0.1:14562 --serial1 udpclient:127.0.0.1:14550 \
  --serial2 udpclient:127.0.0.1:14572) >"$R/rover.log" 2>&1 </dev/null & PIDLER+=($!)

ac kopru.log ros2 run ros_gz_bridge parameter_bridge \
  /dron/kamera@sensor_msgs/msg/Image[gz.msgs.Image /dron/derinlik@sensor_msgs/msg/Image[gz.msgs.Image \
  /dron/renkli_kamera@sensor_msgs/msg/Image[gz.msgs.Image \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /platform/ayir@std_msgs/msg/Empty]gz.msgs.Empty /platform/kilitle@std_msgs/msg/Empty]gz.msgs.Empty
if [ -f ika_iha/gorev_dugumu.py ]; then
  ac algi.log "$PY" -u -m ika_iha.algi_dugumu
  ac rover_dugumu.log "$PY" -u -m ika_iha.rover_dugumu
  ac gorev.log "$PY" -u -m ika_iha.gorev_dugumu
fi
if [ $ARAYUZ = 1 ] && [ -f lgc/lgc.py ]; then ac lgc.log "$PY" -u lgc/lgc.py --sim; fi
if [ $PENCERE = 1 ] && [ $SITL = 1 ]; then       # otopilot başına bir MAVProxy ucu
  MP="$HOME/venv-ardupilot/bin/mavproxy.py"
  ac sitl_dron.log xterm -T "SITL - Dron (ArduCopter)" -fa Monospace -fs 10 -bg '#111418' -fg '#dfe6ee' \
    -e "$MP" --master udpin:127.0.0.1:14571 --state-basedir "$R" --logfile dron_mavproxy.tlog --streamrate 2
  ac sitl_rover.log xterm -T "SITL - Rover (ArduRover)" -fa Monospace -fs 10 -bg '#111418' -fg '#dfe6ee' \
    -e "$MP" --master udpin:127.0.0.1:14572 --state-basedir "$R" --logfile rover_mavproxy.tlog --streamrate 2
fi
if [ $PENCERE = 1 ]; then ac pencere.log /usr/bin/python3 scripts/pencere_diz.py; fi
echo "Hazır. Kapatmak için Ctrl+C. Kayıtlar: run/"
wait "${PIDLER[0]}"
