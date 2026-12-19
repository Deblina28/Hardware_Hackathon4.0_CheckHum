"""Chipped-vs-healthy gear classifier: features, training, leave-one-recording-out check, live server.

numpy + scipy only (no scikit-learn).

  python -I gear_model.py train  [--data DIR]     fit on DIR/{healthy,chipped}_*.npz -> gear_model.npz
  python -I gear_model.py eval   [--data DIR]     leave-one-recording-out accuracy
  python -I gear_model.py serve  [--port 8765]    local server used by the "Live prediction" tab of
                                                  dashboard_record.html (POST /predict)

The same feature code runs in training and live: a 6 s buffer is filtered, then the 2 s window from
t=2 s to t=4 s is analysed.  IMU channel rotation (FIFO misalignment seen in some takes) is removed by
finding which of the 6 positions carries gravity.
"""
import sys, os, glob, json, argparse, struct, time
import numpy as np
from scipy.signal import welch, butter, sosfiltfilt, hilbert
from scipy.stats import kurtosis

FS_I, FS_M = 1000, 16000
BUF_S, PRE_S, WIN_S = 6, 2, 2
HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, 'gear_model.npz')
MICB = np.geomspace(50, 7800, 17)
IMUB = np.array([3, 10, 20, 40, 60, 80, 90, 110, 140, 180, 220, 260, 300, 350, 400, 480])
SOS_MIC = butter(4, 20, 'highpass', fs=FS_M, output='sos')
SOS_IMU = butter(4, 3, 'highpass', fs=FS_I, output='sos')
SOS_ENV = butter(4, [1000, 4000], 'bandpass', fs=FS_M, output='sos')
AX = ['ax', 'ay', 'az', 'gx', 'gy', 'gz']


def rotate_fix(flat):
    """flat: 1-D int stream of IMU values. Drop k values so gravity (~7600 LSB) sits on index 2."""
    n = len(flat) // 6 * 6
    m = flat[:n].reshape(-1, 6).astype(float).mean(0)
    g = int(np.argmin(np.abs(m - 7600)))
    k = (g - 2) % 6
    x = flat[k:]
    return x[:len(x) // 6 * 6].reshape(-1, 6).astype(float), k


def feat_window(X, m, strict=True):
    """X (6000,6) aligned IMU, m (96000,) mic, both a 6 s buffer. Returns (dict, reject_reason)."""
    X = sosfiltfilt(SOS_IMU, X - X.mean(0), axis=0)
    m = sosfiltfilt(SOS_MIC, m - m.mean())
    if (np.abs(X) > 30000).any():
        return None, 'IMU saturated'
    ref = np.median(np.abs(X), 0) * 1.4826 + 1e-9
    mref = np.median(np.abs(m)) * 1.4826 + 1e-9
    i0, nI = PRE_S * FS_I, WIN_S * FS_I
    j0, nM = PRE_S * FS_M, WIN_S * FS_M
    xi, xm = X[i0:i0 + nI], m[j0:j0 + nM]
    iratio = float((np.abs(xi) / ref).max())
    mratio = float(np.abs(xm).max() / mref)
    if strict and iratio > 12:
        return None, 'IMU burst (%.0fx)' % iratio
    if strict and mratio > 12:
        return None, 'mic burst (%.0fx)' % mratio
    em = np.abs(hilbert(sosfiltfilt(SOS_ENV, m)))[j0:j0 + nM]
    F = {}
    f, p = welch(xm, FS_M, nperseg=2048)
    tot = p[(f > 50) & (f < 7800)].sum()
    for a, b in zip(MICB[:-1], MICB[1:]):
        F['mic_rel_%d_%d' % (a, b)] = np.log(p[(f >= a) & (f < b)].sum() / tot)
    F['mic_kurt'] = kurtosis(xm)
    F['mic_crest'] = np.abs(xm).max() / xm.std()
    fe, pe = welch(em - em.mean(), FS_M, nperseg=nM)
    fi, pi = welch(xi, FS_I, nperseg=nI, axis=0)
    pa = pi[:, :3].sum(1)
    sel = (fi > 85) & (fi < 108)
    f0 = fi[sel][np.argmax(pa[sel])]
    etot = pe[(fe > 1) & (fe < 150)].sum()
    for name, fr in [('e_f0_7', f0 / 7), ('e_2f0_7', 2 * f0 / 7), ('e_3f0_7', 3 * f0 / 7), ('e_f0', f0)]:
        F[name] = np.log(pe[np.abs(fe - fr) < 1.0].sum() / etot)
    F['e_kurt'] = kurtosis(em)
    for k, an in enumerate(AX):
        tk = pi[(fi >= 3) & (fi < 480), k].sum()
        for a, b in zip(IMUB[:-1], IMUB[1:]):
            F[an + '_rel_%d_%d' % (a, b)] = np.log(pi[(fi >= a) & (fi < b), k].sum() / tk)
        for h in (1, 2, 3):
            F[an + '_h%d' % h] = np.log(pi[np.abs(fi - h * f0) < 2.5, k].sum() / tk)
        F[an + '_kurt'] = kurtosis(xi[:, k])
    mag = np.stack([np.linalg.norm(xi[:, :3], axis=1), np.linalg.norm(xi[:, 3:], axis=1)], 1)
    mag = mag - mag.mean(0)
    fm, pm = welch(mag, FS_I, nperseg=nI, axis=0)
    for k, an in enumerate(['am', 'gm']):
        tk = pm[(fm >= 3) & (fm < 480), k].sum()
        for a, b in zip(IMUB[:-1], IMUB[1:]):
            F[an + '_rel_%d_%d' % (a, b)] = np.log(pm[(fm >= a) & (fm < b), k].sum() / tk)
        F[an + '_kurt'] = kurtosis(mag[:, k])
    F['_f0'] = f0
    F['_iratio'], F['_mratio'] = iratio, mratio
    return F, None


# ---------------------------------------------------------------- model
def fit_logreg(Z, y, lam=30.0):
    w = np.zeros(Z.shape[1] + 1)
    Zb = np.hstack([Z, np.ones((len(Z), 1))])
    R = np.eye(len(w)) * lam
    R[-1, -1] = 0
    for _ in range(40):
        p = 1 / (1 + np.exp(-np.clip(Zb @ w, -30, 30)))
        H = Zb.T @ (Zb * (p * (1 - p))[:, None]) + R + 1e-6 * np.eye(len(w))
        st = np.linalg.solve(H, Zb.T @ (p - y) + R @ w)
        w -= st
        if np.abs(st).max() < 1e-6:
            break
    return w


def fit(F, y):
    mu, sd = F.mean(0), F.std(0) + 1e-9
    return mu, sd, fit_logreg((F - mu) / sd, y)


def score(model, F):
    mu, sd, w = model
    return np.hstack([(F - mu) / sd, np.ones((len(F), 1))]) @ w


# ---------------------------------------------------------------- data
def load_file(path):
    d = np.load(path)
    imu, t0 = d['imu'], d['imu_t0'].astype(np.int64)
    dt = np.diff(t0)
    br = sorted(set([0] + list(np.where(dt != 18000)[0] + 1) + [len(imu)]))
    out, bad = [], []
    for a, b in zip(br[:-1], br[1:]):
        x, _ = rotate_fix(imu[a:b].reshape(-1).astype(np.int64))
        bm = np.zeros(len(x), bool)
        if a > 0:
            bm[:18] = True
        out.append(x)
        bad.append(bm)
    X = np.concatenate(out)
    B = np.concatenate(bad) | (np.abs(X) > 30000).any(1)
    return X, B, d['mic'].astype(float).reshape(-1)


def build(data_dir):
    files = sorted(glob.glob(os.path.join(data_dir, '*_20*.npz')))
    files = [f for f in files if os.path.basename(f).split('_')[0] in ('healthy', 'chipped')]
    rows, ys, gs, names = [], [], [], None
    for gi, f in enumerate(files):
        X, B, m = load_file(f)
        y = 1 if os.path.basename(f).startswith('chipped') else 0
        dur = min(len(X) / FS_I, len(m) / FS_M)
        for s in range(PRE_S, int(dur - (BUF_S - PRE_S)) + 1):
            a = s - PRE_S
            if B[(a + PRE_S) * FS_I:(a + PRE_S + WIN_S) * FS_I].any():
                continue
            F, why = feat_window(X[a * FS_I:(a + BUF_S) * FS_I], m[a * FS_M:(a + BUF_S) * FS_M])
            if F is None:
                continue
            if names is None:
                names = [k for k in F if not k.startswith('_') and not k.endswith('logrms')]
            rows.append([F[k] for k in names]); ys.append(y); gs.append(gi)
    print('files', len(files), 'windows', len(rows))
    return np.array(rows), np.array(ys), np.array(gs), names, [os.path.basename(f) for f in files]


def cmd_train(a):
    F, y, g, names, files = build(a.data)
    mu, sd, w = fit(F, y)
    np.savez(MODEL, mu=mu, sd=sd, w=w, names=np.array(names), n_files=len(files), n_windows=len(y))
    print('saved', MODEL)


def cmd_eval(a):
    F, y, g, names, files = build(a.data)
    sc = np.zeros(len(y))
    for f in np.unique(g):
        te = g == f
        sc[te] = score(fit(F[~te], y[~te]), F[te])
    print('window accuracy %.3f' % ((sc > 0) == y).mean())
    for f in np.unique(g):
        print('  %-34s true %d  called chipped %.2f' % (files[f], y[g == f][0], (sc[g == f] > 0).mean()))


# ---------------------------------------------------------------- live
class Live:
    def __init__(self):
        z = np.load(MODEL)
        self.model = (z['mu'], z['sd'], z['w'])
        self.names = list(z['names'])

    def predict(self, imu_flat, mic):
        """imu_flat: int16 stream (>= 6 s), mic: int16 stream (>= 6 s)."""
        need_i, need_m = BUF_S * FS_I, BUF_S * FS_M
        if len(imu_flat) < need_i * 6 or len(mic) < need_m:
            return {'status': 'filling', 'have_s': round(min(len(imu_flat) / 6 / FS_I, len(mic) / FS_M), 1)}
        X, k = rotate_fix(imu_flat[-(need_i * 6 + 6):].astype(np.int64))
        X = X[-need_i:]
        F, why = feat_window(X, mic[-need_m:].astype(float), strict=False)  # live: score every window, report burst ratios
        if F is None:
            return {'status': 'rejected', 'why': why, 'rot': k}
        v = np.array([[F[n] for n in self.names]])
        s = float(score(self.model, v)[0])
        return {'status': 'ok', 'score': s, 'p_chipped': float(1 / (1 + np.exp(-np.clip(s, -30, 30)))),
                'rot': k, 'f0': float(F['_f0']), 'iratio': F['_iratio'], 'mratio': F['_mratio']}


def cmd_serve(a):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    live = Live()

    class H(BaseHTTPRequestHandler):
        def _h(self, code=200, body=b'', ct='application/json'):
            self.send_response(code)
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'POST, GET, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', '*')
            self.send_header('Access-Control-Allow-Private-Network', 'true')
            self.send_header('Content-Type', ct)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_OPTIONS(self):
            self._h(204)

        def do_GET(self):
            self._h(200, json.dumps({'model': 'gear', 'windows': int(np.load(MODEL)['n_windows'])}).encode())

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0))
            b = self.rfile.read(n)
            try:
                ni, nm = struct.unpack('<II', b[:8])
                imu = np.frombuffer(b[8:8 + ni * 2], '<i2')
                mic = np.frombuffer(b[8 + ni * 2:8 + ni * 2 + nm * 2], '<i2')
                t = time.time()
                r = live.predict(imu, mic)
                r['ms'] = round((time.time() - t) * 1000)
            except Exception as e:
                r = {'status': 'error', 'why': str(e)}
            self._h(200, json.dumps(r).encode())

        def log_message(self, *a):
            pass

    print('gear model server on http://127.0.0.1:%d  (Ctrl+C to stop)' % a.port)
    ThreadingHTTPServer(('127.0.0.1', a.port), H).serve_forever()


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['train', 'eval', 'serve'])
    ap.add_argument('--data', default=os.path.join(os.path.expanduser('~'), 'Downloads'))
    ap.add_argument('--port', type=int, default=8765)
    a = ap.parse_args()
    {'train': cmd_train, 'eval': cmd_eval, 'serve': cmd_serve}[a.cmd](a)
