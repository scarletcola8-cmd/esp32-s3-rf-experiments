import numpy as np
exec(open('direct_cancel/explore7.py').read().split("t=np.arange")[0])
t=np.arange(Nf)/PRF
M=A-A.mean(0,keepdims=True)
def eca(X, basis_range, fdops):
    cols=[]
    for v in basis_range:
        for fd in fdops:
            cols.append((np.exp(1j*2*np.pi*fd*t)[:,None]*v[None,:]).ravel())
    Bm=np.array(cols).T
    Q,R=np.linalg.qr(Bm)
    dg=np.abs(np.diag(R)); Q=Q[:,dg>1e-8*dg.max()]
    y=X.ravel(); y=y-Q@(Q.conj().T@y)
    return y.reshape(X.shape), Q.shape[1]
def perframe(X,B):
    Bm=np.array(B).T; Q,_=np.linalg.qr(Bm)
    return X-(X@Q.conj())@Q.T
def show(name,X):
    r=rmsprof(X); print(f'{name:64s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
band=lambda c,hw,st=0.1: list(np.arange(c-hw,c+hw+1e-9,st))
B3=[ideal_pulse(k) for k in range(-3,4)]
lines={
 'spur': [13.2845,-13.285],
 'spur+9.1-17.6': [13.2845,-13.285,9.106,-17.622],
}
for nm,fds in lines.items():
    Y,nc=eca(M,B3,[0.0]+fds); show(f'ECA ideal -3..3, doppler 0 + {nm} ({nc})',Y)
# half-integer delay grid
B3h=[ideal_pulse(k/2) for k in range(-6,7)]
Y,nc=eca(M,B3h,[0.0,13.2845,-13.285]); show(f'ECA ideal half-step -3..3, 0+spur ({nc})',Y)
# measured profile basis
Bm3=[shift(p,k) for k in range(-3,4)]
Y,nc=eca(M,Bm3,[0.0,13.2845,-13.285]); show(f'ECA measured-profile shifts -3..3, 0+spur ({nc})',Y)
# notch reference: remove +-13.28 band entirely per bin (not ECA)
F=np.fft.fft(M,axis=0); f=np.fft.fftfreq(Nf,1/PRF)
Fn=F.copy(); Fn[np.abs(np.abs(f)-13.2845)<0.6]=0
show('per-bin notch of +-13.28 Hz band (reference)', np.fft.ifft(Fn,axis=0))
# synthetic echoes
print()
methods={}
def gains(dd, fd, shape='ideal'):
    tmpl = ideal_pulse(dd) if shape=='ideal' else shift(p,dd)
    e=10**(-30/20)*np.exp(1j*2*np.pi*fd*t)[:,None]*tmpl[None,:]
    Ae=A+e
    Me=Ae-Ae.mean(0,keepdims=True)
    res={}
    res['MTI']=Me-M
    for nm,fds in [('ECA 0+spur',[0.0,13.2845,-13.285]), ('ECA 0+spur bands',[0.0]+band(13.2845,0.3)+band(-13.285,0.3)), ('ECA 0+spur+9.1-17.6',[0.0,13.2845,-13.285,9.106,-17.622])]:
        res[nm]=eca(Ae,B3,fds)[0]-eca(A,B3,fds)[0]
    res['per-frame ideal -3..3']=perframe(Ae,B3)-perframe(A,B3)
    out=[]
    for k,v in res.items():
        g=np.vdot(e,v)/np.vdot(e,e)
        # also retained energy ratio
        out.append(f'{k}: {20*np.log10(abs(g)+1e-20):.1f}')
    print(f'synth {shape} echo delay {dd} fd {fd}: '+'; '.join(out))
for dd in [0.5,1.0,2.0,3.0]:
    for fd in [0.0,2.0,5.0,13.2845,-13.285,9.106]:
        gains(dd,fd)
