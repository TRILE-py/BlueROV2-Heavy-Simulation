from evaluate import *
p=D(10)/'bridge01'
a=read(p/'raw.csv');logs=(p/'events.txt').read_text().splitlines()
scan=np.array([[float(x) for x in l.split()[1:]] for l in logs if l.startswith('scan ')])
lamp=np.array([[float(x) for x in l.split()[1:]] for l in logs if l.startswith('lamp ')])
write(D(10)/'scan.csv','t_s samples closest_m',scan)
write(D(10)/'lamp.csv','t_s PWM_us',lamp)
f,ax=fig(2)
ok=a.t>32
ax[0].plot(a.t[ok],a.ping[ok],label='Ping trước')
ax[0].plot(scan[:,0],scan[:,2],label='Min scan 360°')
ax[0].set_ylabel('Khoảng cách (m)');ax[0].set_xlim(32,a.t[-1])
ax[1].step(lamp[:,0],lamp[:,1],label='SERVO9');ax[1].set_ylabel('PWM (µs)');ax[1].set_xlim(32,a.t[-1])
save(f,D(10)/'bridge','World bridge • Mode 22, hai trường nhìn sonar và lệnh đèn')
f,axes=plt.subplots(1,3,figsize=(14,4.3),layout='constrained')
rows=[]
for ax,phase,text in zip(axes,['ntu0','ntu100','lit'],['0 NTU','100 NTU','100 NTU • tăng đèn']):
 img=sorted(p.glob(f'frame_{phase}_*.png'))[-1];t=float(img.stem.split('_')[-1])
 pix=plt.imread(img);ax.imshow(pix);ax.axis('off');ax.set_title(text+f'  /  {t:.2f} s',fontsize=12)
 rows.append([img.name,t,np.mean(pix[:,:,:3]),np.std(pix[:,:,:3]),lamp[np.argmin(abs(lamp[:,0]-t)),1]])
f.suptitle('Ảnh camera mô phỏng tại cọc • cùng lượt bridge01',weight='bold',fontsize=16)
for ext in ['png','pdf']:f.savefig(D(10)/('camera.'+ext),dpi=200)
write(D(10)/'frames.csv','image t_s mean_RGB01 std_RGB01 PWM',rows)
p=D(10)/'gap01'
if (p/'complete.txt').exists():
 a=read(p/'raw.csv');c=a[a.phase=='opening']
 centers=np.array([[x,y] for x in np.arange(-2,3)*1.3 for y in (-.8,.8)])
 dist=np.linalg.norm(np.c_[c.x,c.y][:,None,:]-centers[None,:,:],axis=2).min(1)-.3
 write(D(10)/'gap.csv','t x y ping_m origin_to_pile_m',zip(c.t,c.x,c.y,c.ping,dist))
 f,ax=fig(2)
 for x,y in centers:ax[0].add_patch(plt.Circle((x,y),.3,color='#899ca5'))
 ax[0].plot(c.x,c.y,label='Quỹ đạo tâm');ax[0].axis('equal');ax[0].set_ylim(-1.25,1.25)
 ax[0].set_xlabel('Đông (m)');ax[0].set_ylabel('Bắc (m)')
 ax[1].plot(c.t,c.ping,label='Ping phía trước');ax[1].plot(c.t,dist,label='Gốc thân tới cọc gần nhất')
 ax[1].set_ylabel('Khoảng cách (m)')
 save(f,D(10)/'gap','Mode 22 qua khe • khoảng cách trước và bên hông khác nhau')
