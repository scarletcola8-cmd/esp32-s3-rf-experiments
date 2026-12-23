import numpy as np
d=np.load('results/live_capture.npz')
A=d['bins_ab_aligned']; RP=16; Nf,Nb=A.shape
p=A.mean(0)
FS=40e6;N=1024;BW=20e6
n=np.arange(N,dtype=float)
tx=np.exp(1j*np.pi*(BW/FS)*((n**2)/N-n))
fr=np.fft.fftfreq(N,d=1/FS)
w=np.zeros(N); m=np.abs(fr)<=BW/2
w[m]=0.54+0.46*np.cos(np.pi*fr[m]/(BW/2)); w[0]=0
TXF=np.fft.fft(tx)
resp=np.fft.ifft(TXF*np.conj(TXF)*w); ip=np.argmax(np.abs(resp)); q=np.roll(resp,-ip); q/=q[0]
print('ideal compressed |dB|', np.round(20*np.log10(np.abs(q[np.arange(-6,7)%N])),1))
print('ideal compressed ang', np.round(np.degrees(np.angle(q[np.arange(-6,7)%N])),0))
L=N*64
I=np.fft.fft(q)
up=np.fft.ifft(np.concatenate([I[:N//2],np.zeros(L-N),I[N//2:]]))*64
def ideal_pulse(dd):
    lags=np.arange(-RP,Nb-RP)-dd
    idx=np.round(lags*64).astype(int)%L
    return up[idx]
def shift(v, dd):
    k=np.fft.fftfreq(len(v))
    return np.fft.ifft(np.fft.fft(v)*np.exp(-1j*2*np.pi*k*dd))
def db(x): return 20*np.log10(np.abs(x)+1e-15)
def rmsprof(X): return np.sqrt(np.mean(np.abs(X)**2,axis=0))
def show(name,X):
    r=rmsprof(X); print(f'{name:44s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
M=A-A.mean(0,keepdims=True)
show('raw',A); show('MTI',M)
def perframe(X, basis):
    B=np.array(basis).T
    Q,R=np.linalg.qr(B)
    return X - (X@Q.conj())@Q.T
for D in [(-1,1),(-2,2),(-3,3)]:
    b=[ideal_pulse(k) for k in range(D[0],D[1]+1)]
    show(f'ideal-pulse pf basis int {D} cond {np.linalg.cond(np.array(b).T):.0f}',perframe(A,b))
# fit mean profile with ideal delayed copies: is measured profile = sum of ideal delayed copies?
for D,st in [((-3,6),0.5),((-3,6),0.25)]:
    ds=np.arange(D[0],D[1]+1e-9,st)
    B=np.array([ideal_pulse(dd) for dd in ds]).T
    c,res,_,_=np.linalg.lstsq(B,p,rcond=None)
    fit=B@c
    print('fit mean profile delays',D,'step',st,'resid dB', np.round(db((p-fit))[RP-4:RP+9],1))
    print('   coeffs |dB|', np.round(db(c),1), 'delays', ds)
t=np.arange(Nf)/40.01
for dd in [0.5,1.0,2.0,3.0]:
    e=10**(-30/20)*np.exp(1j*2*np.pi*5.0*t)[:,None]*ideal_pulse(dd)[None,:]
    Ae=A+e
    Me=Ae-Ae.mean(0,keepdims=True)
    gm=np.vdot(e,Me-M)/np.vdot(e,e)
    out=[f'MTI {20*np.log10(abs(gm)):.2f}']
    for D in [(-1,1),(-2,2),(-3,3)]:
        b=[ideal_pulse(k) for k in range(D[0],D[1]+1)]
        rec=perframe(Ae,b)-perframe(A,b)
        g=np.vdot(e,rec)/np.vdot(e,e); out.append(f'ideal{D} {20*np.log10(abs(g)):.1f}')
    for D in [(-2,2),(-3,3)]:
        b=[shift(p,k) for k in range(D[0],D[1]+1)]
        rec=perframe(Ae,b)-perframe(A,b)
        g=np.vdot(e,rec)/np.vdot(e,e); out.append(f'meas{D} {20*np.log10(abs(g)):.1f}')
    print(f'synth ideal-shaped echo -30 dB delay {dd} fd 5 Hz, retained gain dB:', '; '.join(out))
