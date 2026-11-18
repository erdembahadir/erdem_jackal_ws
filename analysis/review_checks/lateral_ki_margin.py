import numpy as np
vb=0.27
def run(wn,z,ki,K,tau,T,label):
    w=np.logspace(-3,2,60000); s=1j*w
    G=K*np.exp(-T*s)/(tau*s+1)          # w_cmd -> yaw rate
    ky=wn**2/vb; kp=2*z*wn
    # yaw = G/s * w ; y = vb*yaw/s ; C acts on y and yaw, integral on y
    yaw=G/s; y=vb*yaw/s
    L=kp*yaw+ky*y+ki*y/s
    Ms=np.max(1/abs(1+L))
    # poles: Pade(order 3) of delay
    from numpy.polynomial import polynomial as P
    n=3
    # Pade coefficients
    from scipy.interpolate import pade
    c=[(-T)**k/np.math.factorial(k) if False else 0 for k in range(2*n+1)]
    import math
    c=[(-T)**k/math.factorial(k) for k in range(2*n+1)]
    if T>0:
        p,q=pade(c,n); num_d=np.array(p.coeffs); den_d=np.array(q.coeffs)
    else: num_d=np.array([1.]); den_d=np.array([1.])
    # char: s^2(tau s+1)den_d*s ... open loop L = N/D with G/s... build polynomials
    pol=np.polynomial.polynomial
    # use highest-first np.poly1d
    S=np.poly1d([1,0]); g_n=np.poly1d(num_d)*K; g_d=np.poly1d(den_d)*np.poly1d([tau,1])
    # L = g_n/(g_d) * (kp/s + vb*ky/s^2 + vb*ki/s^3)
    if ki>0: ch=g_d*S**3+g_n*(kp*S**2+vb*ky*S+vb*ki)
    else: ch=g_d*S**2+g_n*(kp*S+vb*ky)
    r=ch.roots
    print(f"{label:34s} Ms {Ms:5.2f}  max Re(pole) {r.real.max():+.4f}  slowest {sorted(r,key=lambda x:-x.real)[:3]}".replace('(','').replace(')',''))
cases=[('design 0.111/0.08',1,0.111,0.08),('ident 0.89/0.16',0.89,0.16,0),('ident 0.66/0.40',0.66,0.40,0)]
for z in (1.0,0.8):
  for ki in (0,0.01,0.005,0.003):
    for n,K,tau,T in cases:
        run(0.2262,z,ki,K,tau,T,f"PID-slow z{z} ki{ki} {n}")
