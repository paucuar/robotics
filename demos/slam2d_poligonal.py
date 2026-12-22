"""
SLAM 2D como si fuera una poligonal cerrada.

Un robot da dos vueltas a un rectángulo. Cada paso mide su desplazamiento
relativo con odometría (ruedas/IMU) -> como los ejes de una poligonal.
Integrar solo la odometría acumula deriva (poligonal abierta, sin redundancia).
En la segunda vuelta el robot "reconoce" sitios por los que ya pasó
(loop closures, p. ej. con LiDAR) -> observaciones redundantes.
Con eso se ajusta todo por mínimos cuadrados (observaciones indirectas,
Gauss-Newton), igual que en Métodos Topográficos:

    N = Aᵀ P A        dx = N⁻¹ Aᵀ P w        σ0² = vᵀ P v / (m - u)

Datum: la pose 0 se fija (como fijar una base conocida).
Uso:  python demos/slam2d_poligonal.py
Requisitos: numpy, matplotlib
"""
import numpy as np
import matplotlib.pyplot as plt

rng = np.random.default_rng(42)


# ---------------------------------------------------------------- geometría
def wrap(a):
    """Normaliza ángulos a [-pi, pi)."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def rel(xi, xj):
    """Pose j vista desde el sistema local de la pose i -> (dx, dy, dθ)."""
    dx, dy = xj[0] - xi[0], xj[1] - xi[1]
    c, s = np.cos(xi[2]), np.sin(xi[2])
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(xj[2] - xi[2])])


def compose(xi, z):
    """Avanza desde la pose i con un desplazamiento relativo z."""
    c, s = np.cos(xi[2]), np.sin(xi[2])
    return np.array([xi[0] + c * z[0] - s * z[1],
                     xi[1] + s * z[0] + c * z[1],
                     wrap(xi[2] + z[2])])


# ---------------------------------------------------------- simulación
LARGO, ANCHO, VUELTAS = 20, 10, 2
movs = []
for _ in range(VUELTAS):
    for lado in (LARGO, ANCHO, LARGO, ANCHO):
        movs += [np.array([1.0, 0, 0])] * (lado - 1)
        movs.append(np.array([1.0, 0, np.pi / 2]))  # avanza y gira en la esquina
PASOS_VUELTA = len(movs) // VUELTAS

real = [np.zeros(3)]
for u in movs:
    real.append(compose(real[-1], u))
real = np.array(real)
n = len(real)

SIG_ODO = np.array([0.05, 0.05, np.deg2rad(1.0)])   # odometría: m, m, rad
SIG_LC = np.array([0.02, 0.02, np.deg2rad(0.3)])    # loop closure (LiDAR)

obs = []  # (i, j, z, sigmas, tipo)
for i in range(n - 1):
    z = rel(real[i], real[i + 1]) + rng.normal(0, SIG_ODO)
    obs.append((i, i + 1, z, SIG_ODO, "odo"))
for j in range(PASOS_VUELTA, n, 5):                 # cada 5 poses de la 2ª vuelta
    i = j - PASOS_VUELTA
    z = rel(real[i], real[j]) + rng.normal(0, SIG_LC)
    obs.append((i, j, z, SIG_LC, "lc"))

# Aproximación inicial = integrar la odometría (deriva)
odo = [np.zeros(3)]
for (i, j, z, _, t) in obs:
    if t == "odo":
        odo.append(compose(odo[-1], z))
odo = np.array(odo)


# ------------------------------------------------- ajuste por MM.CC.
def jac_num(xi, xj, eps=1e-6):
    """Derivadas de rel() respecto a xi y xj (diferencias centrales)."""
    Ai, Aj = np.zeros((3, 3)), np.zeros((3, 3))
    for k in range(3):
        d = np.zeros(3); d[k] = eps
        for A, a, b in ((Ai, xi + d, xi - d), (Aj, xj + d, xj - d)):
            fp = rel(a, xj) if A is Ai else rel(xi, a)
            fm = rel(b, xj) if A is Ai else rel(xi, b)
            diff = fp - fm
            diff[2] = wrap(diff[2])
            A[:, k] = diff / (2 * eps)
    return Ai, Aj


def ajustar(x0, obs, iters=20):
    x = x0.copy()
    m, u = 3 * len(obs), 3 * (len(x) - 1)           # pose 0 fija (datum)
    for it in range(iters):
        A = np.zeros((m, 3 * len(x)))
        w = np.zeros(m)
        p = np.zeros(m)
        for r, (i, j, z, sig, _) in enumerate(obs):
            f = rel(x[i], x[j])
            res = z - f
            res[2] = wrap(res[2])
            Ai, Aj = jac_num(x[i], x[j])
            A[3*r:3*r+3, 3*i:3*i+3] = Ai
            A[3*r:3*r+3, 3*j:3*j+3] = Aj
            w[3*r:3*r+3] = res
            p[3*r:3*r+3] = 1 / sig**2
        A = A[:, 3:]                                # quita columnas del datum
        N = A.T @ (p[:, None] * A)
        dx = np.linalg.solve(N, A.T @ (p * w))
        x[1:] += dx.reshape(-1, 3)
        x[:, 2] = wrap(x[:, 2])
        if np.abs(dx).max() < 1e-9:
            break
    v = -w                                          # residuos en la solución
    s0 = np.sqrt(v @ (p * v) / (m - u))
    Qxx = np.linalg.inv(N)
    return x, it + 1, s0, Qxx, m, u


aj, iters, s0, Qxx, m, u = ajustar(odo, obs)


# ---------------------------------------------------------- resultados
def emc(est):
    return np.sqrt(np.mean(np.sum((est[:, :2] - real[:, :2])**2, axis=1)))


print(f"Poses: {n} | Observaciones: {m} | Incógnitas: {u} | Redundancia: {m-u}")
print(f"Iteraciones Gauss-Newton: {iters}")
print(f"σ0 a posteriori: {s0:.3f}  (≈1 si los pesos a priori son realistas)")
print(f"EMC posición solo odometría: {emc(odo):.3f} m")
print(f"EMC posición ajustada:       {emc(aj):.3f} m")
print(f"Error de cierre odometría (última vs. primera vuelta): "
      f"{np.linalg.norm(odo[-1, :2] - odo[PASOS_VUELTA, :2]):.3f} m")


def elipse(ax, c, C, k, **kw):
    val, vec = np.linalg.eigh(C)
    t = np.linspace(0, 2 * np.pi, 60)
    pts = vec @ (np.sqrt(np.maximum(val, 0))[:, None] * np.vstack([np.cos(t), np.sin(t)]))
    ax.plot(c[0] + k * pts[0], c[1] + k * pts[1], **kw)


fig, ax = plt.subplots(figsize=(9, 6))
ax.plot(real[:, 0], real[:, 1], "k--", lw=1, label="Trayectoria real")
ax.plot(odo[:, 0], odo[:, 1], color="tab:red", lw=1.5, label="Solo odometría (deriva)")
ax.plot(aj[:, 0], aj[:, 1], color="tab:blue", lw=2, label="Ajustada por MM.CC.")
lc = [j for (i, j, _, _, t) in obs if t == "lc"]
ax.plot(aj[lc, 0], aj[lc, 1], "o", color="tab:green", ms=6, label="Sitios reconocidos (loop closures)")
K = 5
for idx in range(10, n, 10):
    C = Qxx[3*(idx-1):3*(idx-1)+2, 3*(idx-1):3*(idx-1)+2] * s0**2
    elipse(ax, aj[idx], C, K, color="tab:blue", lw=0.8)
ax.plot([], [], color="tab:blue", lw=0.8, label=f"Elipses de error 1σ (×{K})")
ax.plot(0, 0, "k^", ms=9, label="Pose 0 (datum fijo)")
ax.set_aspect("equal")
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title(f"SLAM 2D = poligonal cerrada ajustada  |  σ0 = {s0:.2f}")
ax.legend(loc="center", fontsize=8)
ax.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("slam2d_resultado.png", dpi=150)
plt.show()
