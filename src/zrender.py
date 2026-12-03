import numpy as np, matplotlib
from PIL import Image
def rasterize(items, fname, elev=15, azim=-60, size=700, bg=(255,255,255), title=None):
    """items: list of (manifold, hexcolor). Orthographic z-buffer render with simple lighting."""
    tris, cols = [], []
    for man, c in items:
        mm = man.to_mesh(); v = np.array(mm.vert_properties)[:, :3]; t = v[np.array(mm.tri_verts)]
        tris.append(t); cols.append(np.tile(matplotlib.colors.to_rgb(c), (len(t), 1)))
    T = np.concatenate(tris); C = np.concatenate(cols)
    e, a = np.radians(elev), np.radians(azim)
    # camera basis (matplotlib-like convention)
    fwd = -np.array([np.cos(e)*np.cos(a), np.cos(e)*np.sin(a), np.sin(e)])   # view direction
    right = np.cross(fwd, [0,0,1]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    P = np.stack([T@right, T@up, T@fwd], -1)            # (n,3,3) screen x,y,depth
    n = np.cross(T[:,1]-T[:,0], T[:,2]-T[:,0]); n /= np.linalg.norm(n,axis=1)[:,None]+1e-12
    L1 = -fwd*0.6 + up*0.6 + right*0.3; L1/=np.linalg.norm(L1)
    shade = 0.30 + 0.55*np.abs(n@L1) + 0.15*np.abs(n@(-fwd))
    col = np.clip(C*shade[:,None],0,1)
    xy = P[:,:,:2].reshape(-1,2); lo, hi = xy.min(0), xy.max(0)
    s = (size*0.9)/ (hi-lo).max(); off = (size - (hi-lo)*s)/2
    sx = (P[:,:,0]-lo[0])*s+off[0]; sy = size-((P[:,:,1]-lo[1])*s+off[1]); d = P[:,:,2]
    zb = np.full((size,size), np.inf); img = np.ones((size,size,3))*np.array(bg)/255
    for i in range(len(T)):
        x0,x1 = int(max(0,np.floor(sx[i].min()))), int(min(size-1,np.ceil(sx[i].max())))
        y0,y1 = int(max(0,np.floor(sy[i].min()))), int(min(size-1,np.ceil(sy[i].max())))
        if x1<x0 or y1<y0: continue
        X,Y = np.meshgrid(np.arange(x0,x1+1)+0.5, np.arange(y0,y1+1)+0.5)
        (ax_,bx,cx),(ay,by,cy) = sx[i], sy[i]
        den = (by-cy)*(ax_-cx)+(cx-bx)*(ay-cy)
        if abs(den) < 1e-12: continue
        w0 = ((by-cy)*(X-cx)+(cx-bx)*(Y-cy))/den; w1 = ((cy-ay)*(X-cx)+(ax_-cx)*(Y-cy))/den; w2 = 1-w0-w1
        m = (w0>=-1e-6)&(w1>=-1e-6)&(w2>=-1e-6)
        if not m.any(): continue
        z = w0*d[i,0]+w1*d[i,1]+w2*d[i,2]
        sub = zb[y0:y1+1,x0:x1+1]; upd = m & (z<sub)
        sub[upd] = z[upd]; img[y0:y1+1,x0:x1+1][upd] = col[i]
    im = Image.fromarray((img*255).astype(np.uint8))
    if title:
        from PIL import ImageDraw; ImageDraw.Draw(im).text((10,10), title, fill=(0,0,0))
    im.save(fname)
