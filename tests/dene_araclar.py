"""Elle deneme: iki araç bağlanıyor mu, rover sürüyor mu, dron kalkıp iniyor mu?"""
import time, subprocess
from ika_iha.arac import Arac
from ika_iha import ayar as A
d=Arac("dron",A.DRON_PORT,1); r=Arac("rover",A.ROVER_PORT,2)
def bekle(f,s,ad):
    t=time.time()
    while time.time()-t<s:
        if f(): print("TAMAM",ad,round(time.time()-t,1)); return True
        time.sleep(.2)
    print("ZAMAN AŞIMI",ad); return False
bekle(lambda:d.hazir and r.hazir,60,"hazır")
print("dron",d.x,d.y,d.z,d.yon,"rover",r.x,r.y,r.z,r.yon,"bat",d.batarya)
for _ in range(20):
    r.mod_iste("GUIDED"); r.arm_iste(); time.sleep(1)
    if r.arm and r.mod=="GUIDED": break
x0,y0=r.x,r.y
for _ in range(60):
    r.git(x0+6,y0+2); time.sleep(.25)
print("rover",r.x-x0,r.y-y0,r.yon,"dron fark",d.x-r.x,d.y-r.y)
r.mod_iste("HOLD"); time.sleep(3)
subprocess.run(["gz","topic","-t","/platform/ayir","-m","gz.msgs.Empty","-p","unused: true"])
for _ in range(30):
    d.mod_iste("GUIDED"); d.arm_iste(); time.sleep(1)
    if d.arm and d.mod=="GUIDED": break
z0=d.z; d.kalkis(6); bekle(lambda:d.z-z0>5.5,25,"kalkış")
print("dron",d.x,d.y,d.z-z0,"bat",d.batarya)
time.sleep(5); d.mod_iste("LAND"); bekle(lambda:not d.arm,50,"iniş")
print("dron-rover",d.x-r.x,d.y-r.y,d.z-z0)
