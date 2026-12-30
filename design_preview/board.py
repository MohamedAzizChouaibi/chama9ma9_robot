"""Puts the slim previews on one labelled picture."""
from PIL import Image,ImageDraw,ImageFont
F=lambda s,b=0:ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf'%('-Bold' if b else ''),s)
w,h1,h2,h3,c,g=960,640,500,740,92,12; W=Image.new('RGB',(2*w+g,h1+h2+h3+2*g+c),(255,255,255)); d=ImageDraw.Draw(W)
I=lambda k,n:Image.open('slim_'+k+'_'+n+'.png').convert('RGB')
for i,(k,n,t,p) in enumerate((('Y','1  Yellow','Spot style: yellow covers, black legs','624 g PLA'),('S','2  Silver','Unitree style: round hip motors, slim camera head','644 g PLA'))):
    x=i*(w+g); W.paste(I(k,'hero').resize((w,h1),Image.LANCZOS),(x,0))
    W.paste(I(k,'side').resize((w,h1),Image.LANCZOS).crop((0,124,w,124+h2)),(x,h1+g))
    bw=round(768*w/h3); W.paste(I(k,'arm').crop((80,0,80+bw,768)).resize((w,h3),Image.LANCZOS),(x,h1+h2+2*g))
    y=h1+h2+h3+2*g; d.text((x+16,y+12),n,font=F(30,1),fill=(20,22,25)); d.text((x+16,y+56),t,font=F(19),fill=(90,95,100)); d.text((x+w-16-d.textlength(p,font=F(26,1)),y+16),p,font=F(26,1),fill=(20,22,25))
W.save('designs_slim.png'); print(W.size)
