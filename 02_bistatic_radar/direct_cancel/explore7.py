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
    r=rmsprof(X); print(f'{name:58s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
t=np.arange(Nf)/PRF
def demod(X,fx):
    return np.mean(X*np.exp(-1j*2*np.pi*fx*t)[:,None],axis=0)
M=A-A.mean(0,keepdims=True)
show('MTI',M)
# estimate spur frequencies precisely: maximize power
def fine(center):
    fs=np.linspace(center-0.3,center+0.3,1201)
    pw=[np.sum(np.abs(demod(M,fx))**2) for fx in fs]
    return fs[int(np.argmax(pw))]
fsp=fine(13.3); fsn=fine(-13.3)
print('spur freqs', fsp, fsn)
for fx in [fsp, fsn, fine(9.1), fine(-17.6)]:
    v=demod(M,fx)
    print(f'profile at {fx:.3f} Hz |dB|', np.round(db(v)[RP-5:RP+12],1))
    print('    angle', np.round(np.degrees(np.angle(v[RP-5:RP+12])),0))
    # how well explained by delayed ideal pulses? fit with delays -4..8 step 0.05 via LS on grid (ill cond?) use ridge
    grid=np.arange(-6,10,0.1)
    G=np.array([ideal_pulse(g) for g in grid]).T
    c,*_=np.linalg.lstsq(G,v,rcond=1e-3)
    print('    lstsq resid', np.round(db(v-G@c)[RP-5:RP+12],1))
# Which frames: check amplitude modulation vs phase modulation of direct path? direct bin is normalized to 1, so spur is relative.
# Spur vs fractional delay delta
for fx in [fsp,fsn]:
    v=demod(M,fx)
# correlation of per-frame residual with delta
dl=d['delta_ab']
print('corr delta vs residual bin+2 real/imag', np.corrcoef(dl, M[:,RP+2].real)[0,1], np.corrcoef(dl, M[:,RP+2].imag)[0,1])
Sd=np.abs(np.fft.fft(dl-dl.mean()))
ff=np.fft.fftfreq(Nf,1/PRF)
print('delta spectrum peaks', [(round(ff[i],2), round(Sd[i],1)) for i in np.argsort(Sd)[::-1][:6]])
