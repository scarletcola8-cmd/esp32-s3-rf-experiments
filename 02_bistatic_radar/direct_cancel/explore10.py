import numpy as np
exec(open('direct_cancel/explore7.py').read().split("t=np.arange")[0])
t=np.arange(Nf)/PRF
M=A-A.mean(0,keepdims=True)
F=np.fft.fft(M,axis=0)/Nf
f=np.fft.fftfreq(Nf,1/PRF)
tot=np.mean(np.abs(M)**2,axis=0)
for name,mask in [('+-13.28 band (|f-13.28|<0.6)', (np.abs(np.abs(f)-13.2845)<0.6)),
                  ('+-13.28 exact bins +-1', None)]:
    pass
Pk=np.abs(F)**2
band=(np.abs(np.abs(f)-13.2845)<0.6)
print('fraction of MTI residual power in +-13.28 Hz band, dB:', np.round(10*np.log10(Pk[band].sum(0)/tot))[RP-4:RP+9])
print('residual power in band, dB rel direct:', np.round(10*np.log10(Pk[band].sum(0)))[RP-4:RP+9])
print('residual power outside band, dB rel direct:', np.round(10*np.log10(Pk[~band].sum(0)))[RP-4:RP+9])
print('total MTI residual dB:', np.round(10*np.log10(tot))[RP-4:RP+9])
# noise floor estimate: median over doppler of power per bin
print('median doppler bin power * Nf (broadband level) dB:', np.round(10*np.log10(np.median(Pk,axis=0)*Nf))[RP-4:RP+9])
