"""Offline import of MakeHuman CC0 graphic data, NOT MakeHuman program code.
Run with: python scripts/prepare-human.py PATH_TO_PINNED_MAKEHUMAN_FILES
Only helper tights (smooth opaque garment), head/hands, helper eyes/hair survive.
No body-under-suit geometry, genital helper, skin textures, or third-party assets are embedded.
"""
import sys, json, struct, hashlib, collections
from pathlib import Path
import numpy as np
if len(sys.argv)!=2: raise SystemExit("usage: prepare-human.py SOURCE_DIR")
src=Path(sys.argv[1]);out=Path(__file__).resolve().parents[1]/"assets"/"human";out.mkdir(parents=True,exist_ok=True)
raw=[];groups=collections.defaultdict(list);group=""
for line in (src/"base.obj").open(encoding="utf-8"):
    p=line.split()
    if not p:continue
    if p[0]=="v":raw.append(list(map(float,p[1:4])))
    elif p[0]=="g":group=" ".join(p[1:])
    elif p[0]=="f":groups[group].append([int(x.split("/")[0])-1 for x in p[1:]])
v=np.asarray(raw,dtype=np.float64)
target=np.loadtxt(src/"female.target")
v[target[:,0].astype(int)]+=target[:,1:]
floor=v[sorted(set(i for f in groups["helper-tights"] for i in f)),1].min()
scale=1.68/(v[:13380,1].max()-floor)
def normalize(p):
    p=np.asarray(p,dtype=float).copy();p[...,1]-=floor;return p*scale
v=normalize(v)
def j(k):
    return v[list(set(i for f in groups["joint-"+k] for i in f))].mean(axis=0)
joints=[
    j("pelvis"),j("spine-3"),j("spine-1"),j("neck"),j("head"),
    j("l-shoulder"),j("l-elbow"),j("l-hand"),np.mean([j(f"l-finger-{i}-4") for i in [2,3,4,5]],axis=0),
    j("r-shoulder"),j("r-elbow"),j("r-hand"),np.mean([j(f"r-finger-{i}-4") for i in [2,3,4,5]],axis=0),
    j("l-upper-leg"),j("l-knee"),j("l-ankle"),j("l-foot-2"),
    j("r-upper-leg"),j("r-knee"),j("r-ankle"),j("r-foot-2")]
# Same joint ordering as RabbitEngine's documented public BodyRig joint enumeration.
# Bone 3 rotates with neck->head; head vertices map about the head anchor (b).
bones=[(0,1),(1,2),(2,3),(3,4),(5,6),(6,7),(7,8),(9,10),(10,11),(11,12),(13,14),(14,15),(15,16),(17,18),(18,19),(19,20)]
def bm(name):
    side=0 if name.endswith(".L") else 1
    if name.startswith("upperarm"):return 4+side*3
    if name.startswith("lowerarm"):return 5+side*3
    if name.startswith(("finger","metacarpal","wrist")):return 6+side*3
    if name.startswith("upperleg"):return 10+side*3
    if name.startswith("lowerleg"):return 11+side*3
    if name.startswith(("foot","toe")):return 12+side*3
    if name.startswith(("pelvis","root")):return 0
    if name in ("spine04","spine05","spine03"):return 1
    if name.startswith(("spine","breast","clavicle","shoulder")):return 2
    if name.startswith(("neck","head","eye","jaw","oculi","levator","oris","orbicularis","risorius","temporalis","tongue")):return 3
    return None
W=np.zeros((len(v),len(bones)))
for name,arr in json.load(open(src/"default_weights.mhw",encoding="utf-8"))["weights"].items():
    b=bm(name)
    if b is not None:
        for i,w in arr:W[i,b]+=w
rowsum=W.sum(axis=1)
for i in np.flatnonzero(rowsum<1e-8):
    dist=[]
    for a,b in bones:
        A,B=joints[a],joints[b];d=B-A;t=np.clip(np.dot(v[i]-A,d)/np.dot(d,d),0,1)
        dist.append(np.linalg.norm(v[i]-(A+d*t)))
    W[i,np.argmin(dist)]=1
W/=W.sum(axis=1,keepdims=True)
# Extract only head and hands from the body surface. Retain the helper garment as a separate,
# continuous neutral opaque cover of torso/limbs. No undisplayed torso anatomy is retained.
head_faces=[];hand_faces=[]
for f in groups["body"]:
    xyz=v[f]
    if np.min(xyz[:,1])>1.40 and np.max(np.abs(xyz[:,0]))<0.18:head_faces.append(f)
    elif np.min(np.abs(xyz[:,0]))>0.38 and np.max(xyz[:,1])<1.17 and min(W[f,6]+W[f,9])>0.18:hand_faces.append(f)
# Head's actual cut plane verified against helper neck overlap (helper y max roughly 1.49 m).
# Skin head and eye; hand is a matte glove. No textures outside these selected surfaces.
pieces=[("suit",groups["helper-tights"]),("head",head_faces),("gloves",hand_faces),("eyeL",groups["helper-l-eye"]),("eyeR",groups["helper-r-eye"])]
for label,faces in pieces: print(label,len(faces))
def mesh(faces):
    ids=sorted(set(i for f in faces for i in f));rev={i:k for k,i in enumerate(ids)}
    arr=np.hstack([v[ids],W[ids]])
    return arr,[tuple(rev[i] for i in f) for f in faces]
def subdiv(a,faces):
    """Catmull-Clark with boundary rule, preserving attribute weights by interpolation."""
    nv=len(a);facepts=np.asarray([a[list(f)].mean(axis=0) for f in faces]);edges=collections.defaultdict(list)
    vf=[[] for _ in range(nv)];ve=[[] for _ in range(nv)]
    for fi,f in enumerate(faces):
        for i in f:vf[i].append(fi)
        for i,k in zip(f,f[1:]+f[:1]):key=tuple(sorted((i,k)));edges[key].append(fi)
    ep={};epts=[]
    for (i,k),fs in edges.items():
        ve[i].append(k);ve[k].append(i);ep[(i,k)]=nv+len(epts)
        epts.append((a[i]+a[k]+sum(facepts[x] for x in fs))/(2+len(fs)) if len(fs)==2 else (a[i]+a[k])/2)
    old=a.copy()
    for i,ns in enumerate(ve):
        if not ns:continue
        bd=[x for x in ns if len(edges[tuple(sorted((i,x)))])!=2]
        if len(bd)==2:old[i]=(6*a[i]+a[bd[0]]+a[bd[1]])/8
        elif not bd:
            n=len(ns);ff=facepts[vf[i]].mean(axis=0);rr=(a[i]+a[ns]).mean(axis=0)*0.5
            old[i]=(ff+2*rr+(n-3)*a[i])/n
    data=np.vstack([old,epts,facepts]);res=[]
    for fi,f in enumerate(faces):
        mid=nv+len(epts)+fi
        for n,i in enumerate(f):
            p=f[n-1];q=f[(n+1)%len(f)];res.append((i,ep[tuple(sorted((i,q)))],mid,ep[tuple(sorted((p,i)))]))
    return data,res
def palette(label,p):
    x,y,z=p
    if label=="suit":
        base=np.array([0.065,0.105,0.125])
        # Technical sports bodysuit: matte, continuous, not a skin-coloured body surface.
        return (*base,0.78,0.,0.)
    if label=="gloves":return (.043,.065,.075,.82,0.,0.)
    if label=="hair":
        tint=0.90+0.12*np.sin(x*272.+z*159.)
        return (.075*tint,.025*tint,.011*tint,.40,0.,0.)
    if label in ("eyeL","eyeR"):
        center=j("l-eye" if label=="eyeL" else "r-eye")
        d=p-center;rr=np.linalg.norm(d[:2])
        if d[2]>0 and rr<0.0061:
            if rr<0.0026:return (.009,.006,.003,.20,0.,0.)
            return (.11,.064,.023,.24,0.,0.)
        return (.75,.73,.68,.27,0.,0.)
    # Face shading from contour coordinates: a mild warm cheek/lip hue, not photographic texture.
    # The helper hair cards hid the face; use neutral short hair colouring of the scalp instead.
    # No externally licensed texture or eye make-up is assumed.
    hairline=1.567+0.060*np.clip((z-0.01)/0.105,0,1)
    if y>hairline and abs(x)<0.12:
        tint=0.93+0.07*np.sin(x*430+y*329.+z*159.)
        return (.075*tint,.025*tint,.012*tint,.51,0.,0.)
    mouth=j("mouth"); lip=np.exp(-((y-mouth[1])/0.0105)**2-((x-mouth[0])/0.028)**6)*np.clip((z-0.105)/0.035,0,1)
    cheek=np.exp(-((abs(x)-0.055)/0.032)**2-((y-1.555)/0.036)**2)*max(0.,min(1.,z*10))
    return (.56+.015*cheek-.12*lip,.31-.025*cheek-.12*lip,.24-.018*cheek-.06*lip,.50,0.,1.)
def build(detail):
    attrs=[];ix=[];sections=[];offset=0
    for label,faces in pieces:
        a,fs=mesh(faces)
        # One level close across garment/head, second level eye geometry for a smoother iris.
        steps=(1 if detail=="far" else 2) if label=="suit" else (0 if detail=="far" else 1)
        if label.startswith("eye"):steps=1 if detail=="far" else 2
        for _ in range(steps):a,fs=subdiv(a,fs)
        start=len(ix)
        for f in fs:
            for i in range(1,len(f)-1):
                ids=[offset+f[0],offset+f[i],offset+f[i+1]]
                if len(set(ids))==3:ix.extend(ids)
        for row in a:
            p=row[:3];weights=row[3:];idx=np.argsort(weights)[-4:][::-1]
            ws=weights[idx];ws/=ws.sum();attrs.append((p,idx,ws,palette(label,p)))
        sections.append((label,len(a),len(ix)-start));offset+=len(a)
    binpath=out/(detail+".mesh")
    with binpath.open("wb") as file:
        file.write(b"RABHUM01");file.write(struct.pack("<III",len(attrs),len(ix),len(bones)))
        for ai,bi in bones:file.write(struct.pack("<II6f",ai,bi,*joints[ai],*joints[bi]))
        for p,idx,w,mat in attrs:file.write(struct.pack("<3f4I4f6f",*p,*idx,*w,*mat))
        file.write(np.asarray(ix,dtype="<u4").tobytes())
    return {"vertices":len(attrs),"triangles":len(ix)//3,"sections":sections,"sha256":hashlib.sha256(binpath.read_bytes()).hexdigest()}
meta={k:build(k) for k in ("close","far")}
meta["upstream"]={"url":"https://github.com/makehumancommunity/makehuman","revision":"a8bc2d54ff0ac92e78ff71431b1023eda42bf482","license":"CC0-1.0 graphics data; no AGPL program code copied","sha256":{n:hashlib.sha256((src/n).read_bytes()).hexdigest() for n in ["base.obj","female.target","default_weights.mhw","default.mhskel"]}}
(out/"provenance.json").write_text(json.dumps(meta,indent=2),encoding="utf8")
print(json.dumps(meta,indent=2))
