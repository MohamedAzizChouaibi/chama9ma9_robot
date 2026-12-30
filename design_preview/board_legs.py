"""Puts the four leg styles on one labelled picture."""
from PIL import Image,ImageDraw,ImageFont
F=lambda s,b=0:ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf'%('-Bold' if b else ''),s)
w,h1,h2,c,g=960,600,470,84,16; H=h1+h2+c; W=Image.new('RGB',(2*w+g,2*H+g),(255,255,255)); d=ImageDraw.Draw(W)
for i,(n,t,p) in enumerate((('1  Spot','tapered thigh, thin black calf','629 g PLA'),('2  Unitree','round hip, curved calf','653 g PLA'),('3  ANYmal','round motor drums, metal tube calf','629 g PLA'),('4  Slotted','open links, matches your robot arm','612 g PLA'))):
    x=(i%2)*(w+g); y=(i//2)*(H+g); I=lambda n:Image.open('leg_Y%d_%s.png'%(i+1,n)).convert('RGB').resize((w,640),Image.LANCZOS)
    W.paste(I('hero').crop((0,30,w,30+h1)),(x,y)); W.paste(I('side').crop((0,640-h2-20,w,620)).resize((w,h2)),(x,y+h1))
    a=y+h1+h2; d.text((x+16,a+8),n,font=F(30,1),fill=(20,22,25)); d.text((x+16,a+49),t,font=F(19),fill=(90,95,100)); d.text((x+w-16-d.textlength(p,font=F(26,1)),a+12),p,font=F(26,1),fill=(20,22,25))
W.save('leg_styles.png'); print(W.size)
