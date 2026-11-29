"""Yerel ENU <-> enlem/boylam. Ölçek ArduPilot'un Location sınıfıyla aynı."""
import math
from . import ayar as A
KY = 111318.84502145034
KX = KY * math.cos(math.radians(A.ENLEM0))


def enu(enlem, boylam):
    return (boylam - A.BOYLAM0) * KX, (enlem - A.ENLEM0) * KY


def lla(x, y):
    return A.ENLEM0 + y / KY, A.BOYLAM0 + x / KX
