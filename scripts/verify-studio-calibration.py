"""Independent photometric test on the baked cube faces, invoked by CI or manually."""
from pathlib import Path
import math, struct
root=Path(__file__).resolve().parents[1]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def normalize(a):
 k=math.sqrt(dot(a,a));return tuple(x/k for x in a)
def cross(u,v):return (u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
def basis(axis):
 z=normalize(axis);x=normalize(cross((0,1,0),z));return x,cross(z,x),z
def read_cube(n,d):
 x,y,z=d;axis=max(range(3),key=lambda j:abs(d[j]));face=2*axis+int(d[axis]<0)
 u,v=((-z,-y),(z,-y),(x,z),(x,-z),(x,-y),(-x,-y))[face]
 def texcoord(q):
  q=min(15,max(0,(q/abs(d[axis])*.5+.5)*16-.5));return int(q),q-int(q)
 (i,u),(j,v)=texcoord(u),texcoord(v)
 raw=(root/'crates/rabbit-render/assets/studio'/(n+'-irradiance.bin')).read_bytes()
 def at(a,b):return struct.unpack_from('<3e',raw,8*(face*16*16+b*16+a))
 cols=[at(i,j),at(min(15,i+1),j),at(i,min(15,j+1)),at(min(15,i+1),min(15,j+1))]
 ws=[(1-u)*(1-v),u*(1-v),(1-u)*v,u*v]
 return [sum(col[k]*w for col,w in zip(cols,ws)) for k in range(3)]
d=(0,0,1);rot=[dot(col,d) for col in basis((-.64,.40,.85))]
a=basis((-.45,.70,.83));q=tuple(sum(rot[i]*a[i][k] for i in range(3)) for k in range(3))
room,key=read_cube('room',d),read_cube('key',q)
Y=dot([r+k for r,k in zip(room,key)],(.2126,.7152,.0722))
gain=.6986774;grey=.18*gain*Y
assert abs(grey-.18)<.0008,(Y,grey)
print(f'Neutral frontal matte card: E/pi Y {Y:.6f}, EV0 sensor gain {gain:.7f}; output {grey:.6f} (target .18).')
