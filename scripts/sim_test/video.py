"""Video: earlier walk (top) and improved walk (bottom), robot alone / with LiDAR / with arm. python video.py <out.mp4>"""
import os,sys; os.environ.setdefault('MUJOCO_GL','egl')
import robot_test as T,numpy as np,mujoco,subprocess; from multiprocessing import Pool
from PIL import Image,ImageDraw,ImageFont
FPS=25; W,H=640,400; F='/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf'
def job(a):
    case,walk,sec=a; cfg={**T.BASE,**T.CASES[case],**T.TYP,**(T.NEW if walk else {}),'T':sec}
    rs=[T.run({**cfg,'seed':s}) for s in range(100,107)]; v=[r['speed'] if r['ok'] else -1e3 for r in rs]; sd=100+int(np.argsort(v)[3])
    r=T.run({**cfg,'seed':sd,'rec':FPS}); fr=r['frames']; m,N=T.build({**cfg,'play':0.},vis=True); d=mujoco.MjData(m); qa=m.jnt_qposadr[[m.joint(n).id for n in N]]
    m.vis.global_.offwidth=W; m.vis.global_.offheight=H; m.vis.headlight.ambient[:]=.42; m.vis.headlight.diffuse[:]=.35; R=mujoco.Renderer(m,H,W); cam=mujoco.MjvCamera(); cam.lookat[:]=[.40,0,.215]; cam.distance=1.08; cam.azimuth=106; cam.elevation=-13; opt=mujoco.MjvOption(); opt.geomgroup[:]=1
    for g in range(m.ngeom):
        if m.geom_type[g]!=mujoco.mjtGeom.mjGEOM_MESH and m.geom_contype[g] and m.geom_bodyid[g]!=0: m.geom_rgba[g,3]=0
    o=[]
    for q in fr: d.qpos[:7]=q[:7]; d.qpos[qa]=q[7:]; mujoco.mj_forward(m,d); R.update_scene(d,cam,opt); im=R.render().copy(); o.append(np.where((im.max(2)<2)[:,:,None],np.uint8(235),im))
    return case,walk,r['speed'],r['shake'],np.array(o)
def main(out,sec=8.):
    C=('alone','lidar','arm'); J=[(c,w,sec) for w in(0,1) for c in C]
    with Pool(3) as P: R=P.map(job,J,chunksize=1)
    f=ImageFont.truetype(F%'-Bold',20); g=ImageFont.truetype(F%'',16); n=len(R[0][4]); L=dict(alone='Robot alone',lidar='With LiDAR',arm='With arm'); bar=56
    p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','%dx%d'%(3*W,2*(H+bar)),'-r',str(FPS),'-i','-','-c:v','libx264','-pix_fmt','yuv420p','-crf','21',out],stdin=subprocess.PIPE)
    bg=Image.new('RGB',(3*W,2*(H+bar)),'white'); d=ImageDraw.Draw(bg)
    for i,(c,w,v,s,_) in enumerate(R): x=(i%3)*W; y=(i//3)*(H+bar); d.text((x+12,y+6),L[c]+(' - improved walk' if w else ' - earlier walk'),font=f,fill='#111'); d.text((x+12,y+32),'%.0f cm/s, body shake %.0f deg/s'%(v/10,s) if v>=0 else '',font=g,fill='#555')
    bg=np.array(bg)
    for k in range(n):
        im=bg.copy()
        for i,r in enumerate(R): x=(i%3)*W; y=(i//3)*(H+bar)+bar; im[y:y+H,x:x+W]=r[4][k]
        p.stdin.write(im.tobytes())
        if k==int(n*.8): Image.fromarray(im).save(out[:-4]+'.png')
    p.stdin.close(); p.wait()
if __name__=='__main__': main(sys.argv[1],float(sys.argv[2]) if len(sys.argv)>2 else 8.)
