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
print('TXF mag dB at bins', np.round(20*np.log10(np.abs(TXF[[0,1,10,100,200,256,300,400,512]])/np.abs(TXF).max()),1))
for name,MF in [('windowed',np.conj(TXF)*w),('unwindowed',np.conj(TXF)),('window only',w.astype(complex))]:
    ideal=np.fft.ifft(MF); ip=np.argmax(np.abs(ideal)); r=np.roll(ideal,-ip); r/=r[0]
    print(name,'peak',ip, np.round(20*np.log10(np.abs(r[np.arange(-5,6)%N])),1))
# maybe matched filter should be conj(fft(tx)) ... check tx autocorr
ac=np.fft.ifft(np.abs(TXF)**2); ip=np.argmax(np.abs(ac)); r=np.roll(ac,-ip); r/=r[0]
print('autocorr', ip, np.round(20*np.log10(np.abs(r[np.arange(-5,6)%N])),1))
