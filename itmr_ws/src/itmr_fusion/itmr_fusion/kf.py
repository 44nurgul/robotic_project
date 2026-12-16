"""Kalman filtresi ve Covariance Intersection (CI) icin ortak fonksiyonlar.

Durum: x = [px, py, vx, vy], sabit hiz (CV) modeli.
Takipci (local_tracker) ve fuzyon (track_fusion) ayni fonksiyonlari kullanir.
"""

import numpy as np

H = np.hstack((np.eye(2), np.zeros((2, 2))))   # olcum = konum


def F(dt):
    f = np.eye(4)
    f[0, 2] = f[1, 3] = dt
    return f


def Q(dt, q_accel):
    """Beyaz ivme gurultusu: hedef her an q_accel (m/s^2) kadar hiz degistirebilir."""
    a = q_accel ** 2
    q = np.zeros((4, 4))
    q[0, 0] = q[1, 1] = dt ** 4 / 4 * a
    q[0, 2] = q[2, 0] = q[1, 3] = q[3, 1] = dt ** 3 / 2 * a
    q[2, 2] = q[3, 3] = dt ** 2 * a
    return q


def predict(x, P, dt, q_accel):
    """Durumu dt saniye ileri tasi. Zamansal hizalama da bununla yapilir."""
    if dt <= 0.0:
        return x, P
    f = F(dt)
    return f @ x, f @ P @ f.T + Q(dt, q_accel)


def update(x, P, z, R):
    S = H @ P @ H.T + R
    K = P @ H.T @ np.linalg.inv(S)
    x = x + K @ (z - H @ x)
    P = (np.eye(4) - K @ H) @ P
    return x, 0.5 * (P + P.T)


def mahalanobis2(a, Pa, b, Pb):
    """Iki konum tahmini arasindaki Mahalanobis mesafesinin karesi (2 serbestlik derecesi)."""
    d = a - b
    return float(d @ np.linalg.solve(Pa + Pb, d))


def covariance_intersection(xs, Ps):
    """N tahmini, aralarindaki korelasyonu bilmeden guvenli bicimde birlestirir.

        P^-1 = sum(w_i * P_i^-1)
        x    = P * sum(w_i * P_i^-1 * x_i),     sum(w_i) = 1

    Agirliklar (hizli CI): w_i ~ 1 / iz(P_i konum blogu). Belirsiz tahmin daha az agirlik alir.
    Sensor guvenilirligi P_i'ye onceden (sisirme ile) yansitilmis olmalidir.
    Donus: x, P, w
    """
    if len(xs) == 1:
        return xs[0], Ps[0], np.array([1.0])
    w = np.array([1.0 / np.trace(P[:2, :2]) for P in Ps])
    w /= w.sum()
    Y = np.zeros((4, 4))
    y = np.zeros(4)
    for wi, x, P in zip(w, xs, Ps):
        Pi = np.linalg.inv(P)
        Y += wi * Pi
        y += wi * Pi @ x
    P = np.linalg.inv(Y)
    return P @ y, 0.5 * (P + P.T), w
