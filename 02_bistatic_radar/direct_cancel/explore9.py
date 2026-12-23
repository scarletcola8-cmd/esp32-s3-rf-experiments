import numpy as np
exec(open('direct_cancel/explore7.py').read().split("t=np.arange")[0])
t=np.arange(Nf)/PRF
def demod(X,fx):
    return np.mean(X*np.exp(-1j*2*np.pi*fx*t)[:,None],axis=0)
M=A-A.mean(0,keepdims=True)
win=slice(RP-6, RP+13)
for fx in [13.2845,-13.285,9.106,-17.622]:
    v=demod(M,fx)
    line=[]
    for D in [(-2,2),(-3,3),(-4,4),(-6,8)]:
        B=np.array([ideal_pulse(k) for k in range(D[0],D[1]+1)]).T
        Q,R=np.linalg.qr(B); dg=np.abs(np.diag(R)); Q=Q[:,dg>1e-8*dg.max()]
        # project using only window? use full
        proj=Q@(Q.conj().T@v)
        expl=1-np.sum(np.abs(v-proj)**2)/np.sum(np.abs(v)**2)
        line.append(f'{D}: explained {10*np.log10(max(expl,1e-12)):.1f} dB of power, rank {Q.shape[1]}')
    # data-driven: fraction in top? 
    print(f'{fx:+.3f} Hz total power dB', round(10*np.log10(np.sum(np.abs(v)**2)),1), '; '.join(line))
# SVD of residual across all doppler
U,s,Vt=np.linalg.svd(M,full_matrices=False)
print('residual singular values (dB rel direct rms):', np.round(20*np.log10(s[:12]/np.sqrt(Nf)),1))
cum=np.cumsum(s**2)/np.sum(s**2)
print('cum energy', np.round(cum[:12],3))
