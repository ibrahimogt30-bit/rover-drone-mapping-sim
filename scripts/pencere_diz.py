#!/usr/bin/python3
"""Gazebo, LGC ve SITL pencerelerini ekranlara dizer (X11). Sistem python3 ile çalışır (gi/Wnck)."""
import time
import gi
gi.require_version("Wnck", "3.0"); gi.require_version("Gdk", "3.0"); gi.require_version("Gtk", "3.0")
from gi.repository import Gdk, Gtk, Wnck

Gtk.init([])
MASKE = Wnck.WindowMoveResizeMask
TUM = MASKE.X | MASKE.Y | MASKE.WIDTH | MASKE.HEIGHT


def hedefler():
    d = Gdk.Display.get_default()
    e = [d.get_monitor(i).get_workarea() for i in range(d.get_n_monitors())]
    e.sort(key=lambda r: r.x)
    sol, sag = e[0], e[-1]
    if len(e) > 1:           # Gazebo + SITL solda, LGC sağda
        u = int(sol.height * .64)
        y = sol.width // 2
        return {"gazebo": (sol.x, sol.y, sol.width, u), "dron": (sol.x, sol.y + u, y, sol.height - u),
                "rover": (sol.x + y, sol.y + u, y, sol.height - u), "lgc": (sag.x, sag.y, sag.width, sag.height)}
    w, u = sol.width // 2, int(sol.height * .6)
    return {"gazebo": (sol.x, sol.y, w, u), "dron": (sol.x, sol.y + u, w // 2, sol.height - u),
            "rover": (sol.x + w // 2, sol.y + u, w // 2, sol.height - u), "lgc": (sol.x + w, sol.y, w, sol.height)}


def tur(ad):
    a = ad.lower()
    return ("dron" if a.startswith("sitl - dron") else "rover" if a.startswith("sitl - rover")
            else "gazebo" if a.startswith("gazebo") else "lgc" if "(lgc)" in a else None)


def dizildi(p, r):
    return max(abs(a - b) for a, b in zip(p.get_geometry(), r)) < 90      # başlık ve çerçeve payı


# Gazebo açılırken kendi boyutuna döner; hepsi art arda 6 kez yerinde kalana dek sürdür.
h, iyi = hedefler(), {}
ekran = Wnck.Screen.get_default()
bitis = time.time() + 60
while time.time() < bitis and (len(iyi) < 4 or min(iyi.values()) < 6):
    while Gtk.events_pending():
        Gtk.main_iteration()
    ekran.force_update()
    for p in ekran.get_windows():
        t = tur(p.get_name() or "")
        if not t or iyi.get(t, 0) >= 6:
            continue
        if dizildi(p, h[t]):
            iyi[t] = iyi.get(t, 0) + 1
            continue
        p.unmaximize()
        x, y, w, u = h[t]
        p.set_geometry(Wnck.WindowGravity.STATIC, TUM, x + 6, y, w - 12, u - 6)
        if t not in iyi:
            p.activate(Gdk.CURRENT_TIME or 1)
        iyi[t] = 0
    time.sleep(.5)
print("dizilen:", iyi)
