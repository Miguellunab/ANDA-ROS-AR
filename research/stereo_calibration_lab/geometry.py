"""Experimental projective obstacle cues. All thresholds are image pixels."""
import cv2 as cv
import numpy as np

SIZE = (320, 240)
W, H = SIZE
Y, X = np.indices((H, W), dtype=np.float32)
METHODS = ("BM", "SGBM", "ORB")
FLOOR, ABOVE = 1, 2


def transformed(points, matrix):
    return cv.perspectiveTransform(np.asarray(points, np.float64).reshape(-1, 1, 2),
                                   matrix).reshape(-1, 2)


class Rectification:
    def __init__(self, model):
        if not model.get("ok"):
            raise RuntimeError("No se pudo estimar la rectificación")
        scale = np.array([[.5, 0, -.25], [0, .5, -.25], [0, 0, 1.]])
        self.left, self.right = [scale @ model[key] @ np.linalg.inv(scale)
                                 for key in ("H1", "H2")]
        # Carry the negative projective disparity offset instead of clipping it.
        a = transformed(model["P1_in"], scale @ model["H1"])
        b = transformed(model["P2_in"], scale @ model["H2"])
        offset = np.percentile(a[:, 0] - b[:, 0], 2)
        self.minimum = int(np.floor(offset - 7))
        self.count = 64
        self.maps = []
        for matrix in (self.left, self.right):
            coords = transformed(np.column_stack((X.ravel(), Y.ravel())),
                                 np.linalg.inv(matrix)).astype(np.float32).reshape(H, W, 2)
            self.maps.append(cv.convertMaps(coords, None, cv.CV_16SC2))
        valid = np.full((H, W), 255, np.uint8)
        self.valid_left, self.valid_right = [
            cv.erode(cv.remap(valid, *maps, cv.INTER_NEAREST), np.ones((9, 9), np.uint8))
            for maps in [self.nearest_maps(self.left), self.nearest_maps(self.right)]
        ]
        self.equalize = cv.createCLAHE(clipLimit=2., tileGridSize=(8, 8))

    @staticmethod
    def nearest_maps(matrix):
        coords = transformed(np.column_stack((X.ravel(), Y.ravel())),
                             np.linalg.inv(matrix)).astype(np.float32).reshape(H, W, 2)
        return cv.convertMaps(coords, None, cv.CV_16SC2, nninterpolation=True)

    def prepare(self, left, right):
        return [self.equalize.apply(cv.remap(cv.resize(img, SIZE, interpolation=cv.INTER_AREA),
                                             *maps, cv.INTER_LINEAR))
                for img, maps in zip((left, right), self.maps)]

    def original(self, labels):
        return cv.warpPerspective(labels, self.left, SIZE, flags=cv.INTER_NEAREST | cv.WARP_INVERSE_MAP)


class Matcher:
    def __init__(self, method, rect):
        self.method, self.rect = method, rect
        if method == "ORB":
            self.orb = cv.ORB_create(nfeatures=550, fastThreshold=12)
            self.bf = cv.BFMatcher(cv.NORM_HAMMING)
        else:
            self.forward = self.dense_matcher(rect.minimum)
            self.reverse = self.dense_matcher(-rect.minimum - rect.count + 1)

    def dense_matcher(self, minimum):
        count = self.rect.count
        if self.method == "BM":
            bm = cv.StereoBM_create(count, 13)
            bm.setMinDisparity(minimum)
            bm.setUniquenessRatio(12)
            bm.setSpeckleWindowSize(45)
            bm.setSpeckleRange(2)
            return bm
        return cv.StereoSGBM_create(minimum, count, 5, P1=8*25, P2=32*25,
                                  uniquenessRatio=12, speckleWindowSize=45, speckleRange=2)

    def sparse(self, left, right):
        k1, d1 = self.orb.detectAndCompute(left, self.rect.valid_left)
        k2, d2 = self.orb.detectAndCompute(right, self.rect.valid_right)
        if d1 is None or d2 is None:
            return np.empty((0, 3))
        a = np.array([k.pt for k in k1])
        b = np.array([k.pt for k in k2])
        dx = a[:, None, 0] - b[:, 0]
        allowed = (abs(a[:, None, 1] - b[:, 1]) < 1.8)
        allowed &= (dx >= self.rect.minimum) & (dx < self.rect.minimum + self.rect.count)
        mask = allowed.astype(np.uint8)
        forward = self.bf.knnMatch(d1, d2, k=2, mask=mask)
        backward = self.bf.knnMatch(d2, d1, k=1, mask=np.ascontiguousarray(mask.T))
        mutual = {matches[0].queryIdx: matches[0].trainIdx for matches in backward if matches}
        return np.asarray([(*a[m.queryIdx], dx[m.queryIdx, m.trainIdx])
                           for pair in forward if len(pair) == 2
                           for m, n in [pair]
                           if m.distance < .75*n.distance and m.distance <= 55
                           and mutual.get(m.trainIdx) == m.queryIdx]).reshape(-1, 3)

    def dense(self, left, right, raw_left, raw_right):
        d = self.forward.compute(left, right).astype(np.float32) / 16
        r = self.reverse.compute(right, left).astype(np.float32) / 16
        xr = np.rint(X - d).astype(np.int32)
        in_bounds = (xr >= 0) & (xr < W)
        xr = xr.clip(0, W-1)
        rows = Y.astype(np.int32)
        rev = r[rows, xr]
        good = (d >= self.rect.minimum) & (rev >= -self.rect.minimum - self.rect.count + 1)
        good &= in_bounds & (abs(d + rev) <= 1.25)
        good &= (self.rect.valid_left > 0) & (self.rect.valid_right[rows, xr] > 0)
        for raw, matrix, is_right in zip((raw_left, raw_right), (self.rect.left, self.rect.right),
                                        (False, True)):
            raw = cv.resize(raw, SIZE, interpolation=cv.INTER_AREA)
            raw = cv.warpPerspective(raw, matrix, SIZE)
            texture = cv.boxFilter(abs(cv.Laplacian(raw, cv.CV_32F)), -1, (9, 9))
            ok = (texture > 2.5) & (raw > 8) & (raw < 248)
            good &= ok[rows, xr] if is_right else ok
        return d, good

    def evaluate(self, pair, prepared, rng, anchor=None):
        if self.method == "ORB":
            sparse = self.sparse(*prepared)
            plane, domain = fit_plane(sparse, rng, sparse=True)
            labels = np.zeros((H, W), np.uint8)
            if plane is not None:
                x, y, d = sparse.T
                residual = d - design(x, y) @ plane
                classification = classify(x, y, residual, domain)
                for (px, py), label in zip(sparse[:, :2].astype(int), classification):
                    if label:
                        cv.circle(labels, (px, py), 2, int(label), -1)
            return labels, len(sparse), plane, None
        d, valid = self.dense(*prepared, *pair)
        ys, xs = np.nonzero(valid & (Y % 4 == 0) & (X % 4 == 0))
        samples = np.column_stack((xs, ys, d[ys, xs]))
        if anchor is not None:
            samples = samples[anchor[ys, xs] > 0]
        plane, domain = fit_plane(samples, rng, anchored=anchor is not None)
        labels = np.zeros((H, W), np.uint8)
        if plane is not None:
            residual = d - (plane[0]*X + plane[1]*Y + plane[2])
            labels = classify(X, Y, residual, domain)
            labels[~valid] = 0
            n, components, stats, _ = cv.connectedComponentsWithStats((labels == ABOVE).astype(np.uint8))
            keep = stats[:, cv.CC_STAT_AREA] >= 28
            keep[0] = False
            labels[(labels == ABOVE) & ~keep[components]] = 0
        return labels, int(valid.sum()), plane, (d, valid)


def design(x, y):
    return np.column_stack((x, y, np.ones_like(x)))


def fit_plane(points, rng, *, sparse=False, anchored=False):
    """Fit a disparity plane to spatially distributed support, with abstention."""
    x, y, d = points.T
    seed = np.ones(len(y), dtype=bool) if anchored else (
        (y > 83) & (y < 208) & (x > 82) & (x < 263))
    x, y, d = x[seed], y[seed], d[seed]
    minimum = 15 if sparse else 35
    if len(d) < minimum:
        return None, None
    A = design(x, y)
    triplets = rng.integers(0, len(A), size=(84, 3))
    matrices = A[triplets]
    good = abs(np.linalg.det(matrices)) > 250
    candidates = np.linalg.solve(matrices[good], d[triplets[good], None]).squeeze(-1)
    if not anchored:
        # A floor under the rig usually gets closer toward the lower image.
        candidates = candidates[(candidates[:, 1] > .021) &
                                (abs(candidates[:, 0]) < .16) & (candidates[:, 1] < .55)]
    if not len(candidates):
        return None, None
    agreement = abs(A @ candidates.T - d[:, None]) < 1.35
    votes = agreement.sum(axis=0)
    winner = votes.argmax()
    if votes[winner] < max(minimum, (.62 if anchored else .48)*len(A)):
        return None, None
    inlier = agreement[:, winner]
    xi, yi = x[inlier], y[inlier]
    if np.ptp(xi) < (28 if anchored else 54) or np.ptp(yi) < (18 if anchored else 42):
        return None, None
    cells = np.unique((xi // 24).astype(int) + 20*(yi // 24).astype(int))
    if len(cells) < (4 if anchored else 8):
        return None, None
    plane = np.linalg.lstsq(A[inlier], d[inlier], rcond=None)[0]
    hull = cv.convexHull(np.column_stack((xi, yi)).astype(np.int32))
    domain = np.zeros((H, W), np.uint8)
    cv.fillConvexPoly(domain, hull, 1)
    # Allow only local extrapolation, especially near an obstacle edge.
    domain = cv.dilate(domain, cv.getStructuringElement(cv.MORPH_ELLIPSE, (43, 43)))
    return plane, domain


def classify(x, y, residual, domain):
    supported = domain[y.astype(int), x.astype(int)] > 0
    labels = np.zeros(np.shape(residual), np.uint8)
    labels[(abs(residual) <= 1.7) & supported] = FLOOR
    labels[(residual >= 3.2) & supported] = ABOVE
    return labels
