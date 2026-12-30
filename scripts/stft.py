import sys, numpy as np
blk=256
for f in sys.argv[1:]:
    x=np.load(f).astype(np.complex128)
    X=x[:len(x)//blk*blk].reshape(-1,blk); X=X-X.mean(1,keepdims=True)
    S=np.abs(np.fft.fftshift(np.fft.fft(X*np.hanning(blk),axis=1),axes=1))**2
    fq=(np.arange(blk)-blk//2)*16/blk
    med=np.median(S)
    def frac(fmhz): 
        i=np.argmin(np.abs(fq-fmhz)); return np.mean(10*np.log10(S[:,i]/med)>12)
    print(f, 'time fraction with a >12 dB line at -8: %.2f  +6.88: %.2f  -6.88: %.2f  +2: %.2f'%(frac(-8),frac(6.875),frac(-6.875),frac(2)))
