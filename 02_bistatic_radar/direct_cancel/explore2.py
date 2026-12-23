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
MF=np.conj(np.fft.fft(tx))*w
ideal=np.fft.ifft(MF); ip=np.argmax(np.abs(ideal)); ideal=np.roll(ideal,-ip); ideal/=ideal[0]
# upsample ideal to fine grid
L=N*64
I=np.fft.fft(ideal)
up=np.fft.ifft(np.concatenate([I[:N//2],np.zeros(L-N),I[N//2:]]))*64
def ideal_pulse(dd):
    # ideal compressed pulse delayed by dd samples, sampled at the 64 stored bins (-16..47)
    lags=np.arange(-RP,Nb-RP)-dd
    idx=np.round(lags*64).astype(int)%L
    return up[idx]
q0=ideal_pulse(0)
print('ideal aligned |dB|', np.round(20*np.log10(np.abs(q0[RP-4:RP+8])),1))
print('mean  profile |dB|', np.round(20*np.log10(np.abs(p[RP-4:RP+8])),1))
def shift(v, dd):
    L=len(v); k=np.fft.fftfreq(L)
    return np.fft.ifft(np.fft.fft(v)*np.exp(-1j*2*np.pi*k*dd))
def db(x): return 20*np.log10(np.abs(x)+1e-15)
def rmsprof(X): return np.sqrt(np.mean(np.abs(X)**2,axis=0))
def show(name,X):
    r=rmsprof(X); print(f'{name:44s}', np.round(db(r)[RP-4:RP+9],1), ' +9..+20 med', round(float(np.median(db(r)[RP+9:RP+21])),1))
M=A-A.mean(0,keepdims=True)
show('MTI',M)
def perframe(X, basis):
    B=np.array(basis).T
    Q,R=np.linalg.qr(B)
    # drop negligible columns
    return X - (X@Q.conj())@Q.T, B
for D in [(-1,1),(-2,2),(-3,3),(-4,4)]:
    b=[ideal_pulse(k) for k in range(D[0],D[1]+1)]
    Y,_=perframe(A,b); show(f'ideal-pulse basis int {D}',Y)
for D in [(-1,1),(-2,2),(-3,3)]:
    b=[ideal_pulse(k/2) for k in range(2*D[0],2*D[1]+1)]
    Y,_=perframe(A,b); show(f'ideal-pulse basis half-step {D}',Y)
# measured-pulse basis
for D in [(-2,2),(-3,3)]:
    b=[shift(p,k) for k in range(D[0],D[1]+1)]
    Y,_=perframe(A,b); show(f'measured-pulse basis int {D}',Y)
# synthetic echo test: moving echo, -30 dB, doppler 5 Hz, at delay 1.0 and 2.0 bins
t=np.arange(Nf)/40.01
for tmpl_name,tmpl in [('ideal',ideal_pulse),('measured',lambda dd: shift(p,dd))]:
  for dd in [0.5,1.0,1.5,2.0,3.0]:
    for fd in [5.0]:
        e=10**(-30/20)*np.exp(1j*2*np.pi*fd*t)[:,None]*tmpl(dd)[None,:]
        Ae=A+e
        Me=Ae-Ae.mean(0,keepdims=True)
        # recovered echo = difference of outputs with and without echo (linear filters)
        rec_mti = Me-M
        out=[]
        for D in [(-1,1),(-2,2),(-3,3)]:
            b=[ideal_pulse(k) for k in range(D[0],D[1]+1)]
            Y0,_=perframe(A,b); Y1,_=perframe(Ae,b)
            rec=Y1-Y0
            # echo energy retained: projection of recovered onto true echo
            g=np.vdot(e,rec)/np.vdot(e,e)
            out.append(f'ideal{D}: gain {20*np.log10(abs(g)):.1f} dB')
        for D in [(-2,2),(-3,3)]:
            b=[shift(p,k) for k in range(D[0],D[1]+1)]
            Y0,_=perframe(A,b); Y1,_=perframe(Ae,b)
            rec=Y1-Y0
            g=np.vdot(e,rec)/np.vdot(e,e)
            out.append(f'meas{D}: gain {20*np.log10(abs(g)):.1f} dB')
        gm=np.vdot(e,rec_mti)/np.vdot(e,e)
        print(f'synth echo [{tmpl_name} tmpl] delay {dd} fd {fd}: MTI gain {20*np.log10(abs(gm)):.1f} dB; '+'; '.join(out))
