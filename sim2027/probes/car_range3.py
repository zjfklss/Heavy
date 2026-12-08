import numpy as np
from PIL import Image, ImageDraw, ImageFont
CAM_OFF=np.array([0.25,0.20]); CAM_Z0=0.65; MARK_BACK=0.098
E=np.array([0.0,0.2,0.6])
def Rz(a):
    c,s=np.cos(a),np.sin(a); return np.array([[c,-s],[s,c]])
def cam(xc,yc,yaw):
    p=np.array([xc,yc])+Rz(yaw)@CAM_OFF; return p
def beta_of(xc,yc,yaw,e):
    M=E[:2]-MARK_BACK*e[:2]; d=np.array([*cam(xc,yc,yaw),CAM_Z0])-np.array([M[0],M[1],E[2]-MARK_BACK*e[2]])
    return np.degrees(np.arccos(np.clip(d@e/np.linalg.norm(d),-1,1))),np.linalg.norm(d)
# E z for theta=90 is still 0.6, M z = 0.6 (e horizontal) -> use 3D
def beta3(xc,yc,yaw,e):
    C=np.array([*cam(xc,yc,yaw),0.65]); M=E-MARK_BACK*e
    d=C-M; return np.degrees(np.arccos(np.clip(d@e/np.linalg.norm(d),-1,1))),np.linalg.norm(d)
poses=[  # name, x, y, yaw(deg), e
    ("A  theta=+90", 0.15,0.25,   0, np.array([0,1.0,0])),
    ("B  theta=-90", 0.24,0.05, -90, np.array([0,-1.0,0])),
    ("C  theta=0  ", 0.15,0.25,   0, np.array([1.0,0,0])),
]
W,H=1240,560
img=Image.new("RGB",(W,H),"white"); d=ImageDraw.Draw(img)
try:
    f=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",15)
    fs=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",12)
    fc=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansCJK-Regular.ttc",13)
except Exception:
    f=fs=fc=ImageFont.load_default()
x0,x1,y0,y1=50,700,510,40
def px(x): return int(x0+(x+0.55)/(1.15)*(x1-x0))
def py(y): return int(y0+(y+0.55)/(1.2)*(y1-y0))
d.rectangle([px(-1.5),py(0.75),px(0),py(-0.75)],fill=(225,225,228))
d.text((px(-1.0)+8,py(-0.70)),"platform x<=0, 15 cm step",fill=(80,80,80),font=fs)
d.line([(px(0),py(-0.8)),(px(0),py(0.85))],fill=(20,20,20),width=4)
d.text((px(0.01),py(0.80)),"step front face x=0 (car bumper max)",fill=(20,20,20),font=fs)
d.line([(px(-0.6),py(0.75)),(px(1.0),py(0.75))],fill=(150,150,150),width=2)
d.text((px(0.55),py(0.77)),"platform side edge y=0.75",fill=(100,100,100),font=fs)
for xv in (-0.4,-0.2,0.0,0.2,0.4,0.6):
    d.line([(px(xv),py(0.0)-4),(px(xv),py(0.0)+4)],fill="black")
    d.text((px(xv)-12,py(0.0)+8),f"{xv:.1f}",fill="black",font=fs)
d.text((px(0.62),py(0.0)-20),"x (m)",fill="black",font=fs)
for yv in (-0.4,-0.2,0.0,0.2,0.4,0.6):
    d.line([(px(0.0)-4,py(yv)),(px(0.0)+4,py(yv))],fill="black")
    d.text((px(0.0)+8,py(yv)-6),f"{yv:.1f}",fill="black",font=fs)
d.text((px(0.0)+8,py(0.62)-6),"y (m)",fill="black",font=fs)
d.text((px(-0.35),py(0.34)),"E",fill="red",font=f); d.text((px(-0.30),py(0.33)),"(0,0.2,0.6)",fill="red",font=fs)
d.ellipse([px(0)-4,py(0.2)-4,px(0)+4,py(0.2)+4],fill="red")
cols={"A":(200,0,0),"B":(0,90,200),"C":(0,140,60)}
for name,xc,yc,yaw,e in poses:
    yawr=np.radians(yaw); c=cols[name[0]]
    # car footprint: body+wheel box 0.60 x 0.44 centred at chassis
    ctr=np.array([xc,yc]); half=np.array([0.31,0.23])
    cor=[ctr+Rz(yawr)@np.array([sx*half[0],sy*half[1]]) for sx in(-1,1) for sy in(-1,1)]
    cor=[cor[0],cor[2],cor[3],cor[1]] if False else cor
    d.polygon([ (px(p[0]),py(p[1])) for p in cor],outline=c)
    # heading arrow
    hd=ctr+Rz(yawr)@np.array([-0.31,0.0]); hd2=hd+Rz(yawr)@np.array([-0.10,0.0])
    d.line([(px(hd[0]),py(hd[1])),(px(hd2[0]),py(hd2[1]))],fill=c,width=3)
    cp=cam(xc,yc,yawr)
    d.ellipse([px(cp[0])-5,py(cp[1])-5,px(cp[0])+5,py(cp[1])+5],fill=c)
    M=E-MARK_BACK*e; b,r=beta3(xc,yc,yawr,e)
    d.line([(px(cp[0]),py(cp[1])),(px(M[0]),py(M[1]))],fill=c,width=2)
    tx,ty=px(cp[0])+8,py(cp[1])-24
    d.text((tx,ty),f"{name} yaw={yaw:+d}  beta={b:.0f} r={r:.2f}",fill=c,font=fs)
# theta=90 MARK normals
d.line([(px(0),py(0.2)),(px(0.25),py(0.2))],fill=(200,150,0),width=2)
d.text((px(0.12),py(0.21)),"e(+90)",fill=(160,110,0),font=fs)
d.line([(px(0),py(0.2)),(px(-0.25),py(0.2))],fill=(160,110,0),width=2)
d.text((px(-0.42),py(0.21)),"e(-90)",fill=(160,110,0),font=fs)
d.text((px(-0.52),py(0.60)),"top view, camera 0.65 m, beta = MARK incidence",fill="black",font=f)

# right: beta vs lift, phi=0
bx0,bx1,by0,by1=790,1230,470,70
d.line([(bx0,by0),(bx1,by0)],fill="black",width=2); d.line([(bx0,by0),(bx0,by1)],fill="black",width=2)
def pl(l): return int(bx0+(l+0.15)/0.45*(bx1-bx0))
def pb(b): return int(by0+(b/90)*(by1-by0))
d.line([(bx0,pb(55)),(bx1,pb(55))],fill="black",width=2)
d.text((bx0+4,pb(55)-17),"beta 55 gate",fill="black",font=fs)
d.line([(pl(0),by0),(pl(0),by1)],fill="gray",width=2)
d.text((pl(0)+4,by0+6),"real 0.65 m",fill="dimgray",font=fs)
for Ez,c in ((0.5,(0,150,0)),(0.6,(0,100,200)),(0.7,(200,0,0))):
    E2=np.array([0.0,0.2,Ez]); pts=[]
    for L in np.linspace(-0.15,0.30,120):
        M=E2-np.array([0,0,MARK_BACK]); C=np.array([0.15+CAM_OFF[0],0.2-CAM_OFF[1]+CAM_OFF[1],0.65+L])
        dd=C-M; b=np.degrees(np.arccos(dd[2]/np.linalg.norm(dd)))
        pts.append((pl(L),pb(b)))
    d.line(pts,fill=c,width=3)
    d.text((pl(0.06),pb(pts[60][1])+4),f"E_z={Ez:.1f}",fill=c,font=fs)
d.text((bx0,10),"phi=0 (MARK up): beta vs camera lift",fill="black",font=f)
d.text((bx0+120,by0+28),"lift L (m)  z=0.65+L",fill="black",font=fs)
d.text((bx0-44,by1-16),"beta",fill="black",font=fs)
img.save("car_range3.png"); print("ok")
