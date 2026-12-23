import numpy as np
d=np.load('results/live_capture.npz')
A=d['bins_ab_aligned']; RP=16; Nf,Nb=A.shape
PRF=40.01
M=A-A.mean(0,keepdims=True)
F=np.fft.fft(M,axis=0)/Nf
f=np.fft.fftfreq(Nf,1/PRF)
P=np.sum(np.abs(F)**2,axis=1)
order=np.argsort(P)[::-1]
print('slow-time power spectrum peaks (freq Hz, power dB rel max):')
for i in order[:14]:
    print(round(f[i],3), round(10*np.log10(P[i]/P[order[0]]),1))
# fine frequency estimate via zoom around 13.3
for sgn in [1,-1]:
    fs=np.linspace(sgn*13.0, sgn*13.6, 601)
    tt=np.arange(Nf)/PRF
    pw=[np.sum(np.abs(np.exp(-1j*2*np.pi*fx*tt)@M)**2) for fx in fs]
    fx=fs[int(np.argmax(pw))]
    print('fine peak', round(fx,4))
# fit complex exponential at +f0 and -f0 per bin (joint LS)
f0=13.303
for trial in [f0]:
    pass
# spur coherence across bins: phase
