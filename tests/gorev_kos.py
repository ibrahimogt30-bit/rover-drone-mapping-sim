"""Uçtan uca koşu: görevi başlatır, Gazebo gerçeğiyle iniş sapması ve engel mesafesini ölçer."""
import json, math, re, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from gz.transport13 import Node as GN
from gz.msgs10.pose_v_pb2 import Pose_V
from ika_iha.dunya_uret import engeller
hx, hy = float(sys.argv[1]), float(sys.argv[2]); sure = float(sys.argv[3])
gercek = {}
def poz(m):
    for p in m.pose:
        if p.name in ("ika", "dron"):
            gercek[p.name] = (p.position.x, p.position.y, p.position.z, p.orientation)
gn = GN(); gn.subscribe(Pose_V, "/world/arazi/dynamic_pose/info", poz)
rclpy.init(); n = Node("test"); son = {}
def al(m): son.update(json.loads(m.data))
n.create_subscription(String, "/gorev/durum", al, 10)
y = n.create_publisher(String, "/gorev/komut", 10)
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
E_ = engeller(); t0 = time.time(); once = None; bas = False; enyakin = 9e9; son_sapma = None; sapma = []; yazi = 0; egim = 0
while time.time() - t0 < sure:
    time.sleep(.2)
    if not bas and son.get("dron", {}).get("hazir"):
        y.publish(String(data=json.dumps({"hedef": [hx, hy]}))); time.sleep(.5)
        y.publish(String(data=json.dumps({"k": "baslat"}))); bas = time.time(); time.sleep(.5)
    if not gercek or not son: continue
    i, d = gercek["ika"], gercek["dron"]
    m = min((math.hypot(i[0]-e[1], i[1]-e[2]) - (e[3] if e[0]=="kaya" else .2), e[0], round(e[1],1), round(e[2],1)) for e in E_)
    if m[0] < enyakin: enyakin, kim = m[0], m
    if son["durum"] == "TARAMA" and abs(d[0]) < 23 and son["tarama"][0] >= 1:
        (ax, ay), (bx, by) = son["tarama_yolu"][max(0, son["tarama"][0]-1)], son["tarama_yolu"][min(len(son["tarama_yolu"])-1, son["tarama"][0])]
        if abs(ay-by) < .1 and abs(d[1]-ay) < 4: sapma.append(abs(d[1]-ay))
    if son["durum"] != once:
        once = son["durum"]
        print(f"{time.time()-t0:6.1f}s {once:14s} rover=({i[0]:.1f},{i[1]:.1f}) dron-rover={math.hypot(d[0]-i[0],d[1]-i[1]):.2f} dz={d[2]-i[2]:.2f} bat={son['dron']['bat']} kapsama={son['kapsama']:.2f} | {son['mesaj']}", flush=True)
    if time.time()-yazi > 20:
        yazi = time.time()
        print(f"   .. {time.time()-t0:.0f}s {son['durum']} dron=({d[0]:.1f},{d[1]:.1f},{d[2]:.1f}) rover=({i[0]:.1f},{i[1]:.1f}) {son['rover_d'].get('durum')} kapsama={son['kapsama']:.2f} bat={son['dron']['bat']} {son['mesaj']}", flush=True)
    if bas and time.time()-bas > 5 and once in ("TAMAM", "HATA"): break
time.sleep(2); i, d = gercek["ika"], gercek["dron"]
print("SONUÇ", once, "| hedefe", round(math.hypot(i[0]-hx, i[1]-hy), 2), "m | dron-rover", round(math.hypot(d[0]-i[0], d[1]-i[1]), 2),
      "m, dz", round(d[2]-i[2], 2), "| rover merkezi-engel en yakın", round(enyakin, 2), kim, flush=True)
if sapma: sapma.sort(); print(f"şeritten sapma (m): ort {sum(sapma)/len(sapma):.2f}, %95 {sapma[int(len(sapma)*.95)]:.2f}, en çok {sapma[-1]:.2f}, örnek {len(sapma)}", flush=True)
import os; os._exit(0)
