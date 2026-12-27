"""Generate Rabbit's own dimensionless linear HDR studio radiance, no downloaded assets.
Bake split-sum GGX radiance, cosine-convolved irradiance/pi and Smith GGX DFG.
The key is stored independently so PCF can attenuate it without darkening fill.
An offline asset compiler; runtime only uploads small, immutable RGBA16F payloads.
"""
from pathlib import Path
import numpy as np
from math import pi
import json
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'crates/rabbit-render/assets/studio'
OUT.mkdir(parents=True,exist_ok=True)
def unit(v):
    return v / np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)
def basis(d):
    x=unit(np.cross(np.where(abs(d[...,1:2])>.94,[1,0,0],[0,1,0]),d))
    return x,np.cross(d,x)
def dot(a,b):return np.sum(a*b,axis=-1)
def panel(l,axis,w,h,intensity):
    n=unit(np.array(axis));x,y=basis(n)
    z=dot(l,n);den=np.maximum(.001,z)
    q=np.maximum(np.abs(dot(l,x)/(w*den)),np.abs(dot(l,y)/(h*den)))
    edge=np.clip((1.-q)/.045,0,1); factor=(edge*edge*(3-2*edge))*(z>0.)
    return factor[...,None]*np.array(intensity)
def env(l):
    sky=np.clip(l[...,1:2]*.5+.5,0,1)
    room=(1-sky)*[.060,.065,.074]+sky*[.148,.160,.188]
    room+=panel(l,[.75,.03,.69],.36,.63,[.55,.71,.99])
    room+=panel(l,[.48,.46,-.80],.24,.68,[5.8,4.95,4.30])
    room+=panel(l,[-.6,.16,-.75],.09,.61,[1.3,1.54,1.83])
    # Small off-axis rectangular eyelight. It contributes to EVERY material,
    # including integrated irradiance, not a dot painted on the eye.
    room+=panel(l,[-.16,.18,.971],.068,.095,[27.0,26.6,26.0])
    key=panel(l,[-.45,.70,.83],.50,.60,[5.10,5.02,4.90])
    return room,key
def cubedir(i,s):
    a=2*(np.arange(s)+.5)/s-1; u,v=np.meshgrid(a,a);o=np.ones_like(u)
    axes=[(o,-v,-u),(-o,-v,u),(u,o,v),(u,-o,-v),(u,-v,o),(-u,-v,-o)]
    return unit(np.stack(axes[i],axis=-1).reshape(-1,3))
def sequence(s):
    k=np.arange(s,dtype=np.uint32);v=k.copy();r=np.zeros(s,dtype=np.float64)
    for i in range(32):
        r+=(v&1)*(2.**(-1-i));v>>=1
    return (np.arange(s)+.5)/s,2*pi*r
def convolve(d,r,cosine=False):
    if r==0 and not cosine:return env(d)
    m=384 if cosine or r>.40 else 192
    u,phi=sequence(m)
    if cosine:
        z=np.sqrt(1-u);rad=np.sqrt(u)
    else:
        a=max(.001,r*r); hz=np.sqrt((1-u)/(1+(a*a-1)*u))
        z=2*hz*hz-1;rad=2*hz*np.sqrt(np.maximum(0,1-hz*hz))
    # N=V for the GGX split-sum radiance integral.
    local=np.stack([rad*np.cos(phi),rad*np.sin(phi),z],axis=-1)
    weights=np.ones(m) if cosine else np.maximum(z,0); weights/=weights.sum()
    result=[[],[]]
    for j in range(0,len(d),96):
        n=d[j:j+96];x,y=basis(n)
        l=x[:,None,:]*local[None,:,0:1]+y[:,None,:]*local[None,:,1:2]+n[:,None,:]*local[None,:,2:3]
        for k,rgb in enumerate(env(l)):result[k].append(np.sum(rgb*weights[None,:,None],axis=1))
    return [np.concatenate(a) for a in result]
def rgba(x):
    return np.concatenate([x,np.ones((len(x),1))],axis=1).astype('<f2').tobytes()
for typ,start,levels in [('radiance',128,8),('irradiance',16,1)]:
    blobs=[bytearray(),bytearray()]
    for m in range(levels):
        n=start>>m;r=m/(levels-1) if levels>1 else 1.
        for f in range(6):
            for k,face in enumerate(convolve(cubedir(f,n),r,cosine=typ=='irradiance')):
                assert np.isfinite(face).all() and face.min()>=0
                blobs[k].extend(rgba(face))
    for k,name in enumerate(['room','key']):(OUT/f'{name}-{typ}.bin').write_bytes(blobs[k])
# Uncorrelated D and height-correlated Smith V, with Schlick Fresnel basis A+B.
N=64; S=1024;u,phi=sequence(S);nv=(np.arange(N)+.5)/N
sv=np.sqrt(1-nv*nv);lut=[]
for r in (np.arange(N)+.5)/N:
    a=max(.001,r*r);a2=a*a;hz=np.sqrt((1-u)/(1+(a2-1)*u));hx=np.sqrt(1-hz*hz)*np.cos(phi)
    vh=sv[:,None]*hx+nv[:,None]*hz
    nl=np.maximum(0,2*vh*hz-nv[:,None]); nv2=nv[:,None]
    denom=nl*np.sqrt(nv2**2*(1-a2)+a2)+nv2*np.sqrt(nl**2*(1-a2)+a2)
    gvis=2*nl*np.maximum(0,vh)/np.maximum(denom*hz,1e-8)
    f=np.clip(1-vh,0,1)**5; A=np.mean((1-f)*gvis,axis=1);B=np.mean(f*gvis,axis=1)
    lut.append(np.stack([A,B,np.zeros(N)],axis=-1))
lut=np.concatenate(lut); assert np.isfinite(lut).all() and lut.min()>=0 and np.max(lut[:,:2].sum(axis=1))<1.035
(OUT/'dfg.bin').write_bytes(rgba(lut))
print(json.dumps({'files':{p.name:p.stat().st_size for p in OUT.glob('*.bin')},'dfg_white_furnace_range':[float(lut[:,:2].sum(axis=1).min()),float(lut[:,:2].sum(axis=1).max())]}))
