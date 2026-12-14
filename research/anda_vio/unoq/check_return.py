"""Compare motion from a single stereo pair and later left frames with engine poses.
Usage: python check_return.py raw.stream engine.jsonl kalibr_imucam_chain.yaml 5 18 28 42
Times in seconds since first IMU. Requires numpy, opencv-python and PyYAML.
"""
import json
import struct
import sys

import cv2 as cv
import numpy as np
import yaml


def frames(path, times):
    times = list(times)
    start = None
    with open(path, 'rb') as f:
        for h in iter(lambda: f.read(24), b''):
            kind, size, ns, _ = struct.unpack('<c3xIqq', h)
            if start is None and kind == b'I':
                start = ns
            if kind != b'F' or start is None or (ns-start)*1e-9 < times[0]:
                f.seek(size, 1)
                continue
            w, h = struct.unpack('<II', f.read(8))
            yield ns, np.frombuffer(f.read(size-8), np.uint8).reshape(2, h, w)
            times.pop(0)
            if not times:
                return
    raise ValueError('requested time outside recording')


def features(image, camera):
    k, d = cv.SIFT_create(3000).detectAndCompute(image, None)
    if d is None or len(k) < 2:
        raise ValueError('insufficient texture')
    fx, fy, x, y = camera['intrinsics']
    K = np.array([[fx, 0, x], [0, fy, y], [0, 0, 1.]])
    uv = np.array([p.pt for p in k]).reshape(-1, 1, 2)
    rays = cv.fisheye.undistortPoints(uv, K, np.array(camera['distortion_coeffs'])).reshape(-1, 2)
    return rays, d


def match(a, b):
    return [(m.queryIdx, m.trainIdx) for m, n in cv.BFMatcher().knnMatch(a, b, k=2)
            if m.distance < .72*n.distance]


def world(p):
    w, *v = p['q']
    T = np.eye(4)
    T[:3, :3] = cv.Rodrigues(np.array(v)*2*np.arccos(np.clip(w, -1, 1))/max(1e-12, np.linalg.norm(v)))[0]
    T[:3, 3] = p['p']
    return T


def floor_error(first, visual, vio, height=1.2, distance=1.8):
    """Desplazamiento aparente del centro del ancla en suelo plano con óptica ideal.
    Origen de ojos = IMU. Marco inicial nivelado, izquierda y adelante positivos.
    """
    level = world(first)[:3, :3]
    left = level[:, 0].copy()
    left[2] = 0
    left /= np.linalg.norm(left)
    forward = np.cross(left, [0, 0, 1])
    target = distance * forward - np.array([0, 0, height])
    ray = vio[:3, :3].T @ (level.T @ target - vio[:3, 3])
    actual = level @ visual[:3, 3]
    direction = level @ visual[:3, :3] @ ray
    if direction[2] >= -1e-6:
        raise ValueError('ray above horizon')
    hit = actual - (height + actual[2]) / direction[2] * direction
    return np.array([left, forward]) @ (hit - target)


def main(raw, log, config, *seconds):
    cv.setNumThreads(1)
    with open(config) as f:
        cfg = yaml.safe_load(''.join(line for line in f if not line.startswith('%')))
    l, r = cfg['cam0'], cfg['cam1']
    A, B = (np.array(c['T_cam_imu']) for c in (l, r))
    BA = B @ np.linalg.inv(A)
    poses = [json.loads(line) for line in open(log) if line.startswith('{"k":"p"')]
    for index, (ns, (left, right)) in enumerate(frames(raw, list(map(float, seconds)))):
        p = min(poses, key=lambda p: abs(p['t']-(ns+l['timeshift_cam_imu']*1e9)))
        assert p['valid'] and abs(p['t']-ns) < 10000000
        a, d = features(left, l)
        if not index:
            first, desc = p, d
            b, e = features(right, r)
            initial = match(d, e)
            if len(initial) < 12:
                raise ValueError('insufficient stereo matches')
            i, j = np.array(initial).T
            X = cv.triangulatePoints(np.eye(3, 4), BA[:3], a[i].T, b[j].T)
            X = (X[:3]/X[3]).T
            Y = X @ BA[:3, :3].T + BA[:3, 3]
            ok = ((X[:, 2] > .4) & (X[:, 2] < 6) & (Y[:, 2] > .4) &
                  (np.linalg.norm(Y[:, :2]/Y[:, 2:] - b[j], axis=1) < .004))
            points = dict(zip(i[ok], X[ok]))
            print('stereo points', len(points))
            continue
        assert first['e'] == p['e']
        pairs = [(points[i], a[j]) for i, j in match(desc, d) if i in points]
        if len(pairs) < 12:
            print(seconds[index], 'insufficient matches', len(pairs))
            continue
        x, u = map(np.array, zip(*pairs))
        good, w, t, ids = cv.solvePnPRansac(x, u, np.eye(3), None, iterationsCount=300,
                                           reprojectionError=.009, flags=cv.SOLVEPNP_EPNP)
        if not good or len(ids) < 12:
            print(seconds[index], 'insufficient inliers')
            continue
        ids = ids.ravel()
        w, t = cv.solvePnPRefineLM(x[ids], u[ids], np.eye(3), None, w, t)
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = cv.Rodrigues(w)[0], t.ravel()
        visual = np.linalg.inv(A) @ np.linalg.inv(M) @ A
        vio = np.linalg.inv(world(first)) @ world(p)
        print(seconds[index], len(ids), 'of', len(x), 'visual / vio cm',
              *(np.round(T[:3, 3]*100, 1) for T in (visual, vio)),
              'delta cm %.2f deg %.2f' % (100*np.linalg.norm(visual[:3, 3]-vio[:3, 3]),
              np.degrees(np.linalg.norm(cv.Rodrigues(visual[:3, :3].T @ vio[:3, :3])[0]))),
              "floor left/forward cm", np.round(100*floor_error(first, visual, vio), 1))


if __name__ == '__main__':
    main(*sys.argv[1:])
