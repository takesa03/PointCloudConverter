import math, random
from PIL import Image, ImageDraw, ImageFont, ImageFilter
S=4; N=1024*S
def c(v): return int(v*S)
img=Image.new('RGBA',(N,N),(0,0,0,0)); d=ImageDraw.Draw(img)
# 背景（ビューアと同じ紺の角丸）
bg=Image.new('RGBA',(N,N)); g=ImageDraw.Draw(bg)
for y in range(N):
    t=y/N; g.line([(0,y),(N,y)],fill=(int(24-10*t),int(31-12*t),int(46-16*t),255))
mask=Image.new('L',(N,N),0); ImageDraw.Draw(mask).rounded_rectangle([c(12),c(12),c(1012),c(1012)],radius=c(170),fill=255)
img.paste(bg,(0,0),mask); d=ImageDraw.Draw(img)
BLUE=(64,170,255,255)
def grad(t):  # 緑 → シアン
    a=(64,230,150); b=(40,190,240); return tuple(int(a[i]+(b[i]-a[i])*t) for i in range(3))+(255,)
# 点群（右下）: 奥から手前へ、波打つ地形
random.seed(3)
x0,x1,y0,y1=40,990,140,965
rows=17
for r in range(rows):
    t=r/(rows-1); ybase=y0+(y1-y0)*(t**1.25)
    rad=5+13*t; step=17+26*t
    x=x0+(1-t)*10
    while x<=x1-(1-t)*10:
        u=(x-x0)/(x1-x0)
        yy=ybase-(26+14*(1-t))*math.sin(u*5.2+r*0.55)-28*(1-t)*math.exp(-((u-0.7)/0.18)**2)
        col=grad(u); a=int(110+145*t)
        d.ellipse([c(x-rad),c(yy-rad),c(x+rad),c(yy+rad)],fill=col[:3]+(a,))
        x+=step
YEL=(255,196,48,255)
# ファイル（左上）
fx0,fy0,fx1,fy1,fold=86,70,406,440,95
w=c(26)
pts=[(fx0,fy0),(fx1-fold,fy0),(fx1,fy0+fold),(fx1,fy1),(fx0,fy1)]
d.line([(c(x),c(y)) for x,y in pts+[pts[0]]],fill=(14,20,32,255),width=w+c(40),joint='curve')
d.polygon([(c(x),c(y)) for x,y in pts],fill=(58,44,14,255))
d.line([(c(x),c(y)) for x,y in pts+[pts[0]]],fill=YEL,width=w,joint='curve')
d.line([(c(fx1-fold),c(fy0)),(c(fx1-fold),c(fy0+fold)),(c(fx1),c(fy0+fold))],fill=YEL,width=w,joint='curve')
for (x,y) in pts: d.ellipse([c(x-9),c(y-9),c(x+9),c(y+9)],fill=YEL)
try: f=ImageFont.truetype(r'C:\Windows\Fonts\segoeuib.ttf',c(112))
except: f=ImageFont.load_default()
d.text((c((fx0+fx1)/2),c(fy0+fold+135)),'LAS',font=f,fill=(255,236,170,255),anchor='mm')
# 90 度に折れる白い矢印（太く短く、中央よりわずかに下を指す）
WH=(255,255,255,255); DK=(14,20,32,255)
ax=246; top=450; corner=590; end=455; R=55; W=c(72)
path=[(ax,top),(ax,corner-R)]
for k in range(1,31):
    th=math.pi-k*(math.pi/2)/30
    path.append((ax+R+R*math.cos(th), corner-R+R*math.sin(th)))
path.append((end,corner))
head=[(end,corner-105),(end+125,corner),(end,corner+105)]
d.line([(c(x),c(y)) for x,y in path],fill=DK,width=W+c(30),joint='curve')
d.polygon([(c(x+dx),c(y)) for (x,y),dx in zip(head,(-14,16,-14))],fill=DK)
d.line([(c(x),c(y)) for x,y in path],fill=WH,width=W,joint='curve')
d.polygon([(c(x),c(y)) for x,y in head],fill=WH)
from PIL import ImageChops
img.putalpha(ImageChops.multiply(img.getchannel('A'),mask))
out=img.resize((1024,1024),Image.LANCZOS)
out.save(r'D:\Original\Claude\PointCloudConverter\assets\AppIcon.png')
out.save(r'D:\Original\Claude\PointCloudConverter\src\PointCloudConverter.App\AppIcon.ico',sizes=[(256,256),(128,128),(64,64),(48,48),(32,32),(24,24),(16,16)])
