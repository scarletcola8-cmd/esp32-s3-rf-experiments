import numpy as np
d=np.load('results/live_capture.npz')
A=d['bins_ab_aligned']; RP=16; Nf,Nb=A.shape
p=A.mean(0)
PRF=40.01
def shift(v, dd):
    L=len(v); k=np.fft.fftfreq(L)
    return np.fft.ifft(np.fft.fft(v)*np.exp(-1j*2*np.pi*k*dd))
def db(x): return 20*np.log10(np.abs(x)+1e-15)
def rmsprof(X):
    return np.sqrt(np.mean(np.abs(X)**2,axis=0))
def show(name,X):
    r=rmsprof(X); print(f'{name:40s}', np.round(db(r)[RP-4:RP+8],1), ' bins+8..+20 med', round(float(np.median(db(r)[RP+8:RP+21])),1))
M=A-A.mean(0,keepdims=True)
show('raw',A); show('MTI',M)
# per-frame projection
def perframe(X, basis):
    B=np.array(basis).T
    Q,_=np.linalg.qr(B)
    return X - (X@Q.conj())@Q.T
der=(shift(p,0.25)-shift(p,-0.25))/0.5
bases={
 'pf: p only':[p],
 'pf: p + deriv':[p,der],
 'pf: p shifts -1..1':[shift(p,k) for k in (-1,0,1)],
 'pf: p shifts -2..2':[shift(p,k) for k in range(-2,3)],
 'pf: p frac -1..1 step .5':[shift(p,k/2) for k in range(-2,3)],
 'pf: p shifts -3..3':[shift(p,k) for k in range(-3,4)],
}
for n,b in bases.items():
    show(n, perframe(A,b))
    show(n+' (after MTI)', perframe(M,b))
# slow-time ECA: doppler limited
def eca(X, delays, fdops, extra=[]):
    t=np.arange(Nf)/PRF
    cols=[]
    vecs=[shift(p,dd) for dd in delays]+extra
    for v in vecs:
        for fd in fdops:
            cols.append((np.exp(1j*2*np.pi*fd*t)[:,None]*v[None,:]).ravel())
    Bm=np.array(cols).T
    Q,_=np.linalg.qr(Bm)
    y=X.ravel(); y=y-Q@(Q.conj().T@y)
    return y.reshape(X.shape), len(cols)
fd_all=None
for fmax,step in [(1,0.1),(2,0.1),(5,0.1)]:
    fds=np.arange(-fmax,fmax+1e-9,step)
    Y,nc=eca(A,[0],fds)
    show(f'ECA delay0 doppler|+f|<{fmax} ({nc} cols)',Y)
for fmax in [1,2,5]:
    fds=np.arange(-fmax,fmax+1e-9,0.1)
    Y,nc=eca(A,[-1,0,1],fds)
    show(f'ECA delay-1..1 doppler|+f|<{fmax} ({nc} cols)',Y)
