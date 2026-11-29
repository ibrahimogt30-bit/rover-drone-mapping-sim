"""Tek bir ArduPilot aracına MAVLink bağlantısı (arka plan iş parçacığı)."""
import math
import threading
import time
from collections import deque
from pymavlink import mavutil
from . import geo, ayar as A
M = mavutil.mavlink
MODLAR = {"dron": {"GUIDED": 4, "LAND": 9, "BRAKE": 17, "LOITER": 5},
          "rover": {"GUIDED": 15, "HOLD": 4, "MANUAL": 0, "AUTO": 10}}


class Arac:
    def __init__(self, ad, port, sysid, log=print):
        self.ad, self.sysid, self.log = ad, sysid, log
        self.bag = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=250)
        self.x = self.y = self.z = self.yon = None      # ENU m, yon: matematik açısı (rad)
        self.roll = self.pitch = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.mod, self.arm, self.batarya, self.ekf = None, False, None, False
        self.son_hb = 0.0
        self.pozlar = deque(maxlen=600)                 # (boot_s, x, y, z, roll, pitch, yon)
        self.poz_geldi = None
        self._akis_istek = 0.0
        self._kilit = threading.Lock()
        self._calis = True
        threading.Thread(target=self._dongu, daemon=True).start()

    @property
    def bagli(self):
        return time.time() - self.son_hb < 4

    @property
    def hazir(self):
        return self.bagli and self.x is not None and self.ekf

    def kapat(self):
        self._calis = False

    def _dongu(self):
        son_gonder = 0.0
        while self._calis:
            try:
                m = self.bag.recv_match(blocking=True, timeout=0.2)
            except Exception as e:
                self.log(f"{self.ad}: bağlantı hatası {e}")
                time.sleep(0.5)
                continue
            t = time.time()
            if self.son_hb and t - son_gonder > 1:
                son_gonder = t
                with self._kilit:
                    self.bag.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            if m is not None and m.get_srcSystem() == self.sysid:
                try:
                    self._isle(m, t)
                except Exception as e:
                    self.log(f"{self.ad}: {m.get_type()} işlenemedi: {e}")

    def _isle(self, m, t):
        tip = m.get_type()
        if tip == "HEARTBEAT" and m.autopilot != M.MAV_AUTOPILOT_INVALID:
            self.son_hb = t
            self.mod = mavutil.mode_string_v10(m)
            self.arm = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            if t - self._akis_istek > 5:
                self._akis_istek = t
                for mid, hz in ((M.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 25), (M.MAVLINK_MSG_ID_ATTITUDE, 25),
                                (M.MAVLINK_MSG_ID_SYS_STATUS, 2), (M.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2),
                                (M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5)):
                    self.komut(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz)
        elif tip == "ATTITUDE":
            self.roll, self.pitch = m.roll, m.pitch
            self.yon = math.pi / 2 - m.yaw
        elif tip == "GLOBAL_POSITION_INT":
            if m.lat == 0 and m.lon == 0:
                return
            self.x, self.y = geo.enu(m.lat / 1e7, m.lon / 1e7)
            self.z = m.alt / 1000 - A.YUKSEKLIK0
            self.vx, self.vy, self.vz = m.vy / 100, m.vx / 100, -m.vz / 100
            if self.yon is not None:
                p = (m.time_boot_ms / 1000, self.x, self.y, self.z, self.roll, self.pitch, self.yon)
                self.pozlar.append(p)
                if self.poz_geldi:
                    self.poz_geldi(p)
        elif tip == "SYS_STATUS":
            if m.battery_remaining >= 0:
                self.batarya = m.battery_remaining
        elif tip == "EKF_STATUS_REPORT":
            self.ekf = bool(m.flags & M.EKF_POS_HORIZ_ABS) and not m.flags & M.EKF_CONST_POS_MODE
        elif tip == "STATUSTEXT":
            self.log(f"[{self.ad}] {m.text}")

    def komut(self, k, *p):
        p = list(p) + [0] * (7 - len(p))
        with self._kilit:
            self.bag.mav.command_long_send(self.sysid, 1, k, 0, *p)

    def mod_iste(self, mod):
        self.komut(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODLAR[self.ad][mod])

    def arm_iste(self, acik=True):
        self.komut(M.MAV_CMD_COMPONENT_ARM_DISARM, 1 if acik else 0)

    def kalkis(self, irtifa):
        self.komut(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, irtifa)

    def batarya_sifirla(self):
        self.komut(M.MAV_CMD_BATTERY_RESET, 1, 100)

    def git(self, x, y, z=0.0):
        """Konum hedefi (ENU; z: dünya başlangıcına göre)."""
        enlem, boylam = geo.lla(x, y)
        with self._kilit:
            self.bag.mav.set_position_target_global_int_send(
                0, self.sysid, 1, M.MAV_FRAME_GLOBAL_INT, 0b110111111000,
                int(enlem * 1e7), int(boylam * 1e7), z + A.YUKSEKLIK0, 0, 0, 0, 0, 0, 0, 0, 0)

    def hiz(self, vx, vy, vz):
        """ENU hız (m/s)."""
        with self._kilit:
            self.bag.mav.set_position_target_local_ned_send(
                0, self.sysid, 1, M.MAV_FRAME_LOCAL_NED, 0b110111000111,
                0, 0, 0, vy, vx, -vz, 0, 0, 0, 0, 0)
