"""Araziyi, rover ve dron modellerini üretir: python -m ika_iha.dunya_uret"""
import math
import os
import random
import cv2
import numpy as np
from . import ayar as A, gorsel as G

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AP_GZ = os.path.expanduser("~/ardupilot_gazebo/models/iris_with_ardupilot/model.sdf")


def yukseklik(x, y):
    """Yumuşak tepeler + bir dik tümsek; başlangıç çevresi düz."""
    z = 0.8 * np.sin(x / 9.0) * np.cos(y / 11.0) + 0.5 * np.sin((x + y) / 14.0)
    z = z + 2.6 * np.exp(-(((x - 6) ** 2 + (y + 3) ** 2) / (2 * 2.2 ** 2)))
    z = z - 0.35 * G.dere_gucu(x, y)
    kenar = np.clip((44 - np.maximum(np.abs(x), np.abs(y))) / 8, 0, 1)     # ufka düz bağlanır
    z = z * kenar * kenar * (3 - 2 * kenar)
    d = A.yola_uzaklik(x, y)
    k = np.clip((d - 4.0) / 5.0, 0, 1)
    return z * (k * k * (3 - 2 * k))


def engeller(tohum=7):
    """[(tür, x, y, yarıçap, boy)]"""
    r = random.Random(tohum)
    liste = []
    while len(liste) < 48:
        x, y = r.uniform(-27, 27), r.uniform(-27, 27)
        if A.yola_uzaklik(x, y) < 6:
            continue
        if math.hypot(x - 22, y - 22) < 4:      # varsayılan hedef çevresi açık
            continue
        tur = r.choice(["kaya", "agac", "agac", "agac"])
        yc = r.uniform(0.6, 1.5) if tur == "kaya" else r.uniform(1.0, 1.5)
        if all(math.hypot(x - e[1], y - e[2]) > yc + e[3] + 2.6 for e in liste):
            liste.append((tur, x, y, yc, r.uniform(0.7, 1.4) if tur == "kaya" else r.uniform(2.5, 4.0)))
    # rotayı dolanmaya zorlayan duvar
    for i in range(-5, 6):
        x, y = -6 + i * 1.6 + r.uniform(-.25, .25), -i * 1.6 + r.uniform(-.25, .25)
        if not any(math.hypot(x - e[1], y - e[2]) < e[3] + 0.5 for e in liste):
            liste.append(("kaya", x, y, r.uniform(.85, 1.1), r.uniform(.9, 1.3)))
    return liste


def cevre_agaclari(tohum=11):
    """Haritalanan alanın dışındaki orman: yalnız görsel, [(x, y, taç yarıçapı, boy)]."""
    r = random.Random(tohum)
    liste = []
    for _ in range(6000):
        x, y = r.uniform(-80, 80), r.uniform(-80, 80)
        u = max(abs(x), abs(y))
        obek = math.sin(x / 11 + 1) + math.sin(y / 9) + math.sin((x + y) / 15)       # seyrek/sık öbekler
        if u < 33 or len(liste) >= 380 or A.yola_uzaklik(x, y) < 6 or (abs(y - A.BASLANGIC[1]) < 5 and x < -33):
            continue
        if u > 44 and obek < .2 or u <= 44 and obek < -1.2:
            continue
        if all(math.hypot(x - a[0], y - a[1]) > 2.6 for a in liste):
            liste.append((x, y, r.uniform(1.8, 2.8), r.uniform(3.8, 5.8)))
    return liste


def orgu(ad, olcek, poz="0 0 0 0 0 0"):
    return (f"<visual name='{ad.split('.')[0]}'><pose>{poz}</pose><geometry><mesh><uri>model://dogal/{ad}</uri>"
            f"<scale>{olcek}</scale></mesh></geometry></visual>")


def agac_gorseli(i, yc, boy):
    return (orgu("govde.obj", f"1 1 {boy:.2f}") +
            orgu(f"tac{i % len(G.TAC_RENK)}.obj", f"{yc:.2f} {yc:.2f} {yc:.2f}", f"0 0 {boy - yc*.4:.2f} 0 0 {i * 1.3 % 6.28:.2f}"))


def arazi_obj(yol):
    nx, ny = int((G.X1 - G.X0) * 2) + 1, int((G.Y1 - G.Y0) * 2) + 1
    X, Y = np.meshgrid(np.linspace(G.X0, G.X1, nx), np.linspace(G.Y0, G.Y1, ny))
    v = np.c_[X.ravel(), Y.ravel(), yukseklik(X, Y).ravel()]
    uv = np.c_[(v[:, 0] - G.X0) / (G.X1 - G.X0), (v[:, 1] - G.Y0) / (G.Y1 - G.Y0)]
    a = (np.arange(ny - 1)[:, None] * nx + np.arange(nx - 1)).ravel()
    f = np.r_[np.c_[a, a + 1, a + nx + 1], np.c_[a, a + nx + 1, a + nx]]
    G.obj_yaz(yol, v, f, uv, "zemin", "zemin.mtl")


def platform_png(yol, px=1000):
    im = np.full((px, px), 255, np.uint8)
    sozluk = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    o = px / A.PLATFORM_KENAR
    for no, (x, y, k) in A.ISARETLER.items():
        s = int(round(k * o))
        m = cv2.aruco.drawMarker(sozluk, no, s)
        # görüntü yukarı = +x (ileri), sağ = -y
        c, r = int(px / 2 - y * o - s / 2), int(px / 2 - x * o - s / 2)
        im[r:r + s, c:c + s] = m
    cv2.imwrite(yol, im)
    return im


def renk(r, g, b):
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><specular>.1 .1 .1 1</specular></material>"


def kutu(ad, poz, boy, mat, carpisma=True):
    g = f"<pose>{poz} 0 0 0</pose><geometry><box><size>{boy}</size></box></geometry>"
    c = f"<collision name='{ad}_c'>{g}</collision>" if carpisma else ""
    return f"<visual name='{ad}_v'>{g}{mat}</visual>{c}"


PLUGIN_BAS = """<plugin name="ArduPilotPlugin" filename="ArduPilotPlugin">
<fdm_addr>127.0.0.1</fdm_addr><fdm_port_in>{port}</fdm_port_in>
<connectionTimeoutMaxCount>5</connectionTimeoutMaxCount><lock_step>1</lock_step><no_time_sync>1</no_time_sync>
<modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>
<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
<imuName>imu_link::imu_sensor</imuName>"""


def rover_sdf():
    r = 0.2
    tek = ""
    for ad, x, y in (("sol_on", .42, .47), ("sol_arka", -.42, .47), ("sag_on", .42, -.47), ("sag_arka", -.42, -.47)):
        tek += f"""
<link name="{ad}"><pose>{x} {y} {r} -1.5708 0 0</pose>
 <inertial><mass>2</mass><inertia><ixx>.03</ixx><iyy>.03</iyy><izz>.04</izz></inertia></inertial>
 <visual name="v"><geometry><cylinder><radius>{r}</radius><length>.14</length></cylinder></geometry>{renk(.08,.08,.08)}</visual>
 <collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry>
  <surface><friction><ode><mu>0.6</mu><mu2>1.3</mu2><fdir1>0 0 1</fdir1></ode></friction></surface></collision></link>
<joint name="{ad}_j" type="revolute"><parent>base_link</parent><child>{ad}</child>
 <axis><xyz>0 0 1</xyz><limit><effort>60</effort></limit><dynamics><damping>.2</damping></dynamics></axis></joint>"""
    kontrol = ""
    for kanal, adlar in ((0, ("sol_on", "sol_arka")), (2, ("sag_on", "sag_arka"))):
        for ad in adlar:
            kontrol += f"""
<control channel="{kanal}"><jointName>{ad}_j</jointName><useForce>0</useForce><multiplier>24</multiplier><offset>-0.5</offset>
<servo_min>1000</servo_min><servo_max>2000</servo_max><type>VELOCITY</type><p_gain>8</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>
<i_max>0</i_max><i_min>0</i_min><cmd_max>40</cmd_max><cmd_min>-40</cmd_min></control>"""
    P = A.PLATFORM_KENAR
    direk = "".join(kutu(f"direk{i}", f"{x} {y} .54", ".05 .05 .14", renk(.3, .3, .3), False)
                    for i, (x, y) in enumerate(((.4, .28), (.4, -.28), (-.4, .28), (-.4, -.28))))
    return f"""<?xml version="1.0"?><sdf version="1.9"><model name="ika">
<link name="base_link"><inertial><pose>0 0 .28 0 0 0</pose><mass>32</mass>
<inertia><ixx>2</ixx><iyy>3</iyy><izz>4</izz></inertia></inertial>
{kutu("govde", "0 0 .35", "1.05 .68 .25", renk(.75,.35,.05))}
{kutu("far", ".53 0 .36", ".02 .5 .08", renk(.9,.9,.6), False)}
{direk}
<visual name="platform_v"><pose>0 0 {A.PLATFORM_Z-.015} 0 0 0</pose><geometry><box><size>{P} {P} .03</size></box></geometry>{renk(.9,.9,.9)}</visual>
<visual name="isaret_v"><pose>0 0 {A.PLATFORM_Z+.002} 0 0 0</pose><geometry><mesh><uri>model://ika/platform.obj</uri></mesh></geometry></visual>
<collision name="platform_c"><pose>0 0 {A.PLATFORM_Z-.015} 0 0 0</pose><geometry><box><size>{P} {P} .03</size></box></geometry>
<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface></collision></link>
<link name="imu_link"><pose>0 0 .3 0 0 0</pose><inertial><mass>.1</mass><inertia><ixx>.0001</ixx><iyy>.0001</iyy><izz>.0001</izz></inertia></inertial>
<sensor name="imu_sensor" type="imu"><pose degrees="true">0 0 0 180 0 0</pose><always_on>1</always_on><update_rate>1000</update_rate></sensor></link>
<joint name="imu_j" type="fixed"><parent>base_link</parent><child>imu_link</child></joint>
{tek}
<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>
<plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
<parent_link>base_link</parent_link><child_model>dron</child_model><child_link>base_link</child_link>
<detach_topic>/platform/ayir</detach_topic><attach_topic>/platform/kilitle</attach_topic><output_topic>/platform/durum</output_topic></plugin>
{PLUGIN_BAS.format(port=9012)}{kontrol}</plugin>
</model></sdf>"""


def dron_sdf():
    s = open(AP_GZ).read()
    s = s.replace("iris_with_standoffs::", "").replace('name="iris_with_ardupilot"', 'name="dron"')
    s = s.replace("<include>", '<include merge="true">', 1)
    sens = f"""
<link name="kamera_link"><pose>0 0 {A.KAMERA_Z} 0 1.5707963 0</pose>
<inertial><mass>.02</mass><inertia><ixx>.00001</ixx><iyy>.00001</iyy><izz>.00001</izz></inertia></inertial>
<sensor name="inis_kamera" type="camera"><update_rate>10</update_rate><topic>/dron/kamera</topic><always_on>1</always_on>
<camera><horizontal_fov>{A.KAMERA_HFOV}</horizontal_fov><image><width>{A.KAMERA_GEN}</width><height>{A.KAMERA_YUK}</height><format>L8</format></image>
<clip><near>.03</near><far>60</far></clip></camera></sensor>
<sensor name="derinlik" type="depth_camera"><update_rate>5</update_rate><topic>/dron/derinlik</topic><always_on>1</always_on>
<camera><horizontal_fov>{A.DERIN_HFOV}</horizontal_fov><image><width>{A.DERIN_GEN}</width><height>{A.DERIN_YUK}</height><format>R_FLOAT32</format></image>
<clip><near>.1</near><far>45</far></clip></camera></sensor></link>
<link name="seyir_kamera_link"><pose>.06 0 -.03 0 1.5707963 0</pose>
<inertial><mass>.01</mass><inertia><ixx>.00001</ixx><iyy>.00001</iyy><izz>.00001</izz></inertia></inertial>
<sensor name="seyir_kamera" type="camera"><update_rate>15</update_rate><topic>/dron/renkli_kamera</topic><always_on>1</always_on>
<camera><horizontal_fov>1.4</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image>
<clip><near>.05</near><far>300</far></clip></camera></sensor></link>
<joint name="seyir_kamera_j" type="fixed"><parent>base_link</parent><child>seyir_kamera_link</child></joint>
<joint name="kamera_j" type="fixed"><parent>base_link</parent><child>kamera_link</child></joint>
"""
    i = s.index('<plugin name="ArduPilotPlugin"')
    return s[:i] + sens + s[i:]


def dunya_sdf():
    ic = ""
    for i, (tur, x, y, yc, boy) in enumerate(engeller()):
        z = float(yukseklik(np.float64(x), np.float64(y)))
        if tur == "kaya":
            g = f"<pose>0 0 {boy/2-.3} 0 0 0</pose><geometry><cylinder><radius>{yc}</radius><length>{boy+.6}</length></cylinder></geometry>"
            m = f"<collision name='c'>{g}</collision>" + orgu(f"kaya{i % 3}.obj", f"{yc:.2f} {yc:.2f} {boy:.2f}", f"0 0 0 0 0 {i * 1.7 % 6.28:.2f}")
        else:
            g = f"<pose>0 0 {boy/2-.3} 0 0 0</pose><geometry><cylinder><radius>.2</radius><length>{boy}</length></cylinder></geometry>"
            t = f"<pose>0 0 {boy-yc*.4} 0 0 0</pose><geometry><sphere><radius>{yc}</radius></sphere></geometry>"
            m = f"<collision name='c'>{g}</collision><collision name='ct'>{t}</collision>" + agac_gorseli(i, yc, boy)
        ic += f"<model name='engel_{i}'><static>1</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><link name='l'>{m}</link></model>\n"
    for i, (x, y, yc, boy) in enumerate(cevre_agaclari()):
        z = float(yukseklik(np.float64(x), np.float64(y))) if max(abs(x), abs(y)) < 44 else 0.0
        ic += f"<model name='orman_{i}'><static>1</static><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose><link name='l'>{agac_gorseli(i, yc, boy)}</link></model>\n"
    ic += f"<model name='cim'><static>1</static><link name='l'>{orgu('cim.obj', '1 1 1')}</link></model>\n"
    ic += f"<model name='ufuk'><static>1</static><link name='l'>{orgu('ufuk.obj', '1 1 1')}</link></model>\n"
    bx, by = A.BASLANGIC
    z0 = float(yukseklik(np.float64(bx), np.float64(by)))
    return f"""<?xml version="1.0"?><sdf version="1.9"><world name="arazi">
<physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<scene><ambient>.7 .7 .7</ambient><background>.6 .75 .9</background><sky></sky></scene>
<spherical_coordinates><latitude_deg>{A.ENLEM0}</latitude_deg><longitude_deg>{A.BOYLAM0}</longitude_deg><elevation>{A.YUKSEKLIK0}</elevation>
<heading_deg>0</heading_deg><surface_model>EARTH_WGS84</surface_model></spherical_coordinates>
<light type="directional" name="gunes"><cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose><diffuse>.8 .8 .8 1</diffuse>
<specular>.1 .1 .1 1</specular><direction>-.3 .15 -.95</direction></light>
<model name="zemin"><static>1</static><link name="l">
<collision name="c"><geometry><mesh><uri>model://dogal/arazi.obj</uri></mesh></geometry>
<surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface></collision>
<visual name="v"><geometry><mesh><uri>model://dogal/arazi.obj</uri></mesh></geometry></visual></link></model>
{ic}
<include><uri>model://ika</uri><name>ika</name><pose>{bx} {by} {z0+.02:.3f} 0 0 0</pose></include>
<include><uri>model://dron</uri><name>dron</name><pose>{bx} {by} {z0+.02+A.PLATFORM_Z+A.DRON_AYAK+.002:.3f} 0 0 0</pose></include>
</world></sdf>"""


def uret():
    os.makedirs(f"{KOK}/worlds", exist_ok=True)
    for m in ("ika", "dron", "dogal"):
        os.makedirs(f"{KOK}/models/{m}", exist_ok=True)
        with open(f"{KOK}/models/{m}/model.config", "w") as f:
            f.write(f"<?xml version='1.0'?><model><name>{m}</name><sdf version='1.9'>model.sdf</sdf></model>")
    arazi_obj(f"{KOK}/models/dogal/arazi.obj")
    G.uret(f"{KOK}/models/dogal", yukseklik, engeller())
    platform_png(f"{KOK}/models/ika/platform.png")
    h = A.PLATFORM_KENAR / 2
    with open(f"{KOK}/models/ika/platform.obj", "w") as f:   # görüntü üstü = +x
        f.write(f"mtllib platform.mtl\nv {h} {h} 0\nv {h} {-h} 0\nv {-h} {-h} 0\nv {-h} {h} 0\n"
                "vt 0 1\nvt 1 1\nvt 1 0\nvt 0 0\nvn 0 0 1\nusemtl p\nf 1/1/1 4/4/1 3/3/1\nf 1/1/1 3/3/1 2/2/1\n")
    with open(f"{KOK}/models/ika/platform.mtl", "w") as f:
        f.write("newmtl p\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd platform.png\n")
    open(f"{KOK}/models/ika/model.sdf", "w").write(rover_sdf())
    open(f"{KOK}/models/dron/model.sdf", "w").write(dron_sdf())
    open(f"{KOK}/worlds/arazi.sdf", "w").write(dunya_sdf())


if __name__ == "__main__":
    uret()
    print("Dünya ve modeller üretildi.")
