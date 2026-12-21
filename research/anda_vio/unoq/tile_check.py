"""Baldosa de 60 cm de la sesión rXuSHF. Argumentos raw.stream poses.jsonl kalibr_imucam_chain.yaml."""
import json
import sys

import cv2 as cv
import numpy as np
import yaml

from check_return import frames, world

# Juntas aproximadas en L0 y R0, orden cerca izq/der, fondo izq/der.
L = np.array([[[124.3,166],[224.5,165],[133,100.5],[210,99.5]],
              [[127,204],[219,203],[133.3,127],[210,126]],
              [[120,178],[220.5,181],[132,113],[209,114]]]) + [200,140]
R = np.array([[[85,286],[335,275],[116,120],[305,115]],
              [[105,385],[335,370],[113,187],[305,180]],
              [[78,319],[327,313],[107,151],[302,151]]]) / 2.5 + [165,180]
TIMES = [8,25,42]
if __name__ == '__main__' and sys.argv[1:2] == ['--other']:
    sys.argv.pop(1)
    TIMES = [8,31,42]
    L = np.array([[[121,281],[363,272],[139,130],[324,123]],
                  [[124,402],[355,393],[139,216],[330,207]],
                  [[147,318],[385,302],[161,166],[341,156]]])/2.5 + [270,210]
    R = np.array([[[124,280],[369,261],[144,126],[328,112]],
                  [[146,402],[372,381],[150,212],[339,197]],
                  [[153,314],[392,289],[168,162],[350,142]]])/2.5 + [145,200]
TILE = np.array([[0.,0,0],[.6,0,0],[0,.6,0],[.6,.6,0]])


def corners(image, px, camera):
    """Ajusta las juntas en coordenadas normalizadas con el contraste local transversal."""
    fx, fy, cx, cy = camera['intrinsics']
    K = np.array([[fx,0,cx],[0,fy,cy],[0,0,1]])
    D = np.array(camera['distortion_coeffs'])
    lines = []
    for a, b in [(0,1),(2,3),(0,2),(1,3)]:
        v = px[b]-px[a]
        n = np.array([-v[1], v[0]])/np.linalg.norm(v)
        mid = px[a]+np.linspace(.07,.93,80)[:,None]*v
        xy = mid[:,None,:]+np.arange(-5,6)[None,:,None]*n
        gray = cv.remap(image.astype('f'), xy.astype('f'), None, cv.INTER_LINEAR)
        score = (gray[:,:-4]+gray[:,4:])/2-gray[:,2:-2]
        j = score.argmax(axis=1)
        keep = score.max(axis=1) > 1
        uv = xy[np.arange(len(j)),j+2][keep]
        if len(uv) < 20:
            raise ValueError('contraste insuficiente')
        pts = cv.fisheye.undistortPoints(uv.reshape(-1,1,2), K, D)
        dx, dy, x, y = cv.fitLine(pts, cv.DIST_HUBER, .003, .0001, .0001).ravel()
        lines.append([dy,-dx,y*dx-x*dy])
    h = np.array([np.cross(lines[a],lines[b]) for a in (0,1) for b in (2,3)])
    return h[:,:2]/h[:,2:]


def main(raw, log, config):
    with open(config) as fp:
        cfg = yaml.safe_load(''.join(line for line in fp if not line.startswith('%')))
    poses = [json.loads(l) for l in open(log) if l.startswith('{"k":"p"')]
    ref = world(next(x for x in poses if x['valid']))
    left = ref[:3,0].copy()
    left[2] = 0
    left /= np.linalg.norm(left)
    target = ref[:3,3]+1.8*np.cross(left,[0,0,1])-[0,0,1.2]
    for i, (ns, images) in enumerate(frames(raw,TIMES)):
        q = min(poses,key=lambda x:abs(ns-x['t']))
        assert q['valid'] and q['e'] == 0
        v = world(q)[:3,:3].T @ (target-q['p'])
        mats, uv = [], []
        for c, px in enumerate((L[i],R[i])):
            camera = cfg['cam'+str(c)]
            A = np.array(camera['T_cam_imu'])
            rays = corners(images[c],px,camera)
            mats.append(A)
            uv.append(rays)
            ok, w, d = cv.solvePnP(TILE,rays,np.eye(3),None,flags=cv.SOLVEPNP_IPPE)
            assert ok
            M = cv.Rodrigues(w)[0]
            origin = M.T @ (A[:3,3]-d.ravel())
            direction = M.T @ A[:3,:3] @ v
            hit = origin-direction*origin[2]/direction[2]
            print(TIMES[i], c, 'IMU cm', (100*origin).round(1),
                  'ancla cm desde junta siguiente', round(100*hit[1]-60,1))

        Z = mats[1] @ np.linalg.inv(mats[0])
        X = cv.triangulatePoints(np.eye(3,4), Z[:3], uv[0].T, uv[1].T)
        X = (X[:3]/X[3]).T
        print("lados cm", np.round([100*np.linalg.norm(X[a]-X[b])
                                    for a,b in [(0,1),(2,3),(0,2),(1,3)]],1))


if __name__ == '__main__':
    main(*sys.argv[1:])
