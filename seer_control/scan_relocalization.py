"""Bounded scan-to-original-map seed estimation, never sends robot commands."""
import math
import numpy as np


def match_pose(cloud,scan,pose):
    from scipy.spatial import cKDTree
    world=np.asarray(cloud,dtype=float);pts=np.asarray(scan,dtype=float)
    world=world[np.isfinite(world).all(axis=1)];pts=pts[np.isfinite(pts).all(axis=1)]
    if len(world)<100 or len(pts)<80:raise ValueError('실제 위치 보정에 지도/라이다 점이 부족합니다.')
    pts=pts[::max(1,len(pts)//600)];origin=np.asarray(pose[:2]);local=pts-origin
    tree=cKDTree(world);candidates=[]
    def transformed(v):
        c,s=math.cos(v[2]),math.sin(v[2]);return local@np.array([[c,s],[-s,c]])+origin+v[:2]
    for dx in (-.06,0.,.06):
        for dy in (-.06,0.,.06):
            for da in (-math.radians(3),0.,math.radians(3)):
                v=np.array([dx,dy,da]);condition=0.
                for _ in range(18):
                    q=transformed(v);dist,index=tree.query(q)
                    good=dist<.18
                    if np.count_nonzero(good)<80:break
                    cutoff=min(.12,float(np.quantile(dist[good],.85)));good &= dist<=cutoff
                    q=q[good];target=world[index[good]]
                    _,near=tree.query(target,k=8);neighbours=world[near];centered=neighbours-neighbours.mean(axis=1,keepdims=True)
                    cov=np.einsum('nki,nkj->nij',centered,centered)
                    eigen,vectors=np.linalg.eigh(cov);normals=vectors[:,:,0]
                    line=eigen[:,0]<np.maximum(1e-8,eigen[:,1])*.2
                    q=q[line];target=target[line];normals=normals[line]
                    if len(q)<60:break
                    offset=q-origin-v[:2]
                    jac=np.column_stack([normals[:,0],normals[:,1],-normals[:,0]*offset[:,1]+normals[:,1]*offset[:,0]])
                    residual=np.sum(normals*(q-target),axis=1)
                    values=np.linalg.svd(jac,compute_uv=False);condition=values[-1]/max(1e-9,values[0])
                    if condition<.015:break
                    step=np.linalg.lstsq(jac,-residual,rcond=None)[0]
                    step[:2]=np.clip(step[:2],-.025,.025);step[2]=np.clip(step[2],-math.radians(1),math.radians(1))
                    v+=step
                    if np.linalg.norm(v[:2])>.2 or abs(v[2])>math.radians(8):condition=0.;break
                    if np.linalg.norm(step[:2])<.0003 and abs(step[2])<math.radians(.03):break
                if condition<.015:continue
                dist,_=tree.query(transformed(v));good=dist<.12;coverage=float(good.mean())
                if coverage<.65:continue
                rms=float(np.sqrt(np.mean(np.sort(dist[good])[:max(1,int(good.sum()*.85))]**2)))
                if rms>.06:continue
                candidates.append((rms+.001*np.linalg.norm(v[:2]),v.copy(),coverage,rms))
    if not candidates:raise ValueError('지도/라이다에서 유일한 위치 보정값을 찾지 못했습니다. 수동 재배치를 확인하세요.')
    candidates.sort(key=lambda row:row[0]);best=candidates[0]
    for row in candidates[1:]:
        if row[0]-best[0]>.003:break
        if np.linalg.norm(row[1][:2]-best[1][:2])>.08 or abs(row[1][2]-best[1][2])>math.radians(3):
            raise ValueError('서로 다른 위치 후보가 비슷하게 일치합니다. 자동 위치 확정 보류')
    _,delta,coverage,rms=best
    # Avoid rewriting a good pose for sub-millimetre scan noise.
    if np.linalg.norm(delta[:2])<.003 and abs(delta[2])<math.radians(.2):delta[:]=0
    return dict(pose=(pose[0]+float(delta[0]),pose[1]+float(delta[1]),math.atan2(math.sin(pose[2]+delta[2]),math.cos(pose[2]+delta[2]))),delta=delta.tolist(),coverage=coverage,rms_m=rms)
