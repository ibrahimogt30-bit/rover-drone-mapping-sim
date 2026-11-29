"""Haritadaki engelleri gerçek arazi/engel listesiyle karşılaştırır."""
import math, sys, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from ika_iha.dunya_uret import engeller, yukseklik
rclpy.init(); n=Node("olcum"); son=[]
n.create_subscription(OccupancyGrid,"/harita",lambda m:son.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
t=time.time()
while not son and time.time()-t<8: rclpy.spin_once(n,timeout_sec=.5)
m=son[-1]; N=m.info.width; o=np.array(m.data).reshape(N,N); h=m.info.resolution
c=(np.arange(N)+.5)*h-30; X,Y=np.meshgrid(c,c)
g=np.full((N,N),99.)
for e in engeller(): g=np.minimum(g,np.hypot(X-e[1],Y-e[2])-e[3])
zy,zx=np.gradient(yukseklik(X,Y),h); dik=np.hypot(zx,zy)>.4
e=o==100
print("engel hücresi",e.sum(),"sahte (gerçek engele >1 m, dik değil):",(e&(g>1)&~dik).sum(),"kaçan (engel içi, bilinen, işaretsiz):",((g<-.3)&(o>=0)&(o<=50)).sum())
