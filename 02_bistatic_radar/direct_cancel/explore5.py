import numpy as np
d=np.load('results/live_capture.npz')
A=d['bins_ab_aligned']; RP=16; Nf,Nb=A.shape
p=A.mean(0)
PRF=40.01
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
    r=rmsprof(X); print(f'{name:52s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
M=A-A.mean(0,keepdims=True)
show('MTI',M)
# CLEAN-style: estimate static channel taps by matching pursuit on slow-time MEAN profile using ideal pulse dictionary
def clean(prof, grid, n_iter, loop_gain=0.5):
    res=prof.copy(); comps=[]
    G=np.array([ideal_pulse(g) for g in grid])
    for it in range(n_iter):
        corr=G.conj()@res/np.sum(np.abs(G)**2,axis=1)
        j=np.argmax(np.abs(corr))
        comps.append((grid[j], loop_gain*corr[j]))
        res=res-loop_gain*corr[j]*G[j]
    return comps,res
grid=np.arange(-6,12,0.05)
for it in [20,50,100,200]:
    comps,res=clean(p,grid,it)
    print('CLEAN iters',it,'residual of mean profile dB', np.round(db(res)[RP-4:RP+9],1))
comps,_=clean(p,grid,100)
# merge components close in delay
comps=sorted(comps,key=lambda c:-abs(c[1]))
print('top components (delay bins, |dB|):', [(round(float(dd),2), round(float(db(c)),1)) for dd,c in comps[:12]])
t=np.arange(Nf)/PRF
def eca_slowtime(X, basis_range, fdops):
    cols=[]
    for v in basis_range:
        for fd in fdops:
            cols.append((np.exp(1j*2*np.pi*fd*t)[:,None]*v[None,:]).ravel())
    Bm=np.array(cols).T
    Q,_=np.linalg.qr(Bm)
    y=X.ravel(); y=y-Q@(Q.conj().T@y)
    return y.reshape(X.shape)
# static components basis: ideal pulses at CLEAN delays (unique)
def uniq(comps, tol=0.1, thr_db=-40):
    out=[]
    for dd,c in comps:
        if db(c)<thr_db: continue
        if all(abs(dd-o)>tol for o in out): out.append(dd)
    return sorted(out)
for thr in [-30,-40,-50]:
    ds=uniq(comps,0.1,thr)
    print('thr',thr,'delays', [round(float(x),2) for x in ds])
    B=[ideal_pulse(dd) for dd in ds]
    for fmax in [0.0, 0.5, 1.0]:
        fds=np.arange(-fmax,fmax+1e-9,0.1) if fmax>0 else [0.0]
        Y=eca_slowtime(A,B,fds)
        show(f'CLEAN-basis({len(B)}) slowtime ECA |fd|<={fmax}',Y)
    # per frame with same basis
    Bm=np.array(B).T; Q,_=np.linalg.qr(Bm)
    show(f'CLEAN-basis({len(B)}) per-frame projection', A-(A@Q.conj())@Q.T)
