import numpy as np
d=np.load('results/live_capture.npz')
A=d['bins_ab_aligned']; RP=16; Nf,Nb=A.shape
PRF=40.01
p=A.mean(0)
FS=40e6;N=1024;BW=20e6
n=np.arange(N,dtype=float)
tx=np.exp(1j*np.pi*(BW/FS)*((n**2)/N-n))
fr=np.fft.fftfreq(N,d=1/FS)
w=np.zeros(N); m=np.abs(fr)<=BW/2
w[m]=0.54+0.46*np.cos(np.pi*fr[m]/(BW/2)); w[0]=0
TXF=np.fft.fft(tx)
resp=np.fft.ifft(TXF*np.conj(TXF)*w); ip=np.argmax(np.abs(resp)); q=np.roll(resp,-ip); q/=q[0]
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
    r=rmsprof(X); print(f'{name:62s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
t=np.arange(Nf)/PRF
M=A-A.mean(0,keepdims=True)
show('raw',A); show('MTI',M)
def eca(X, basis_range, fdops, rank_tol=1e-8):
    cols=[]
    for v in basis_range:
        for fd in fdops:
            cols.append((np.exp(1j*2*np.pi*fd*t)[:,None]*v[None,:]).ravel())
    Bm=np.array(cols).T
    U,R=np.linalg.qr(Bm)
    dg=np.abs(np.diag(R)); U=U[:,dg>rank_tol*dg.max()]
    y=X.ravel(); y=y-U@(U.conj().T@y)
    return y.reshape(X.shape), U.shape[1]
spur=[13.2845,-13.285]
band=lambda c,hw,st=0.1: list(np.arange(c-hw,c+hw+1e-9,st))
for D in [(-2,2),(-3,3),(-4,4),(-6,8)]:
    B=[ideal_pulse(k) for k in np.arange(D[0],D[1]+1e-9,1.0)]
    for label,fds in [('0', [0.0]), ('0+spur±', [0.0]+spur), ('0+spur bands ±0.3', [0.0]+band(13.2845,0.3)+band(-13.285,0.3)), ]:
        Y,nc=eca(M,B,fds)
        show(f'ideal delays {D} doppler {label} ({nc} dof)',Y)
