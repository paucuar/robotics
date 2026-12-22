# Robotics — De Geomática a Robótica

Repositorio de aprendizaje práctico de robótica móvil, percepción y SLAM partiendo de una base de **Ingeniería en Geomática y Topografía** (Python, NumPy, LiDAR, GNSS/IMU, sistemas de referencia y mínimos cuadrados).

---

## Cómo funciona un robot por dentro

Todo se resume en un bucle de 4 capas:

1. **Percepción:** leer sensores (LiDAR, cámara, IMU, GNSS, encoders) y extraer información útil.
2. **Localización y mapeo:** estimar la pose `(x, y, θ)` y construir el mapa (odometría, filtro de Kalman, SLAM).
3. **Planificación:** calcular una ruta sin obstáculos (A\*, RRT).
4. **Control:** convertir la ruta en órdenes para motores o actuadores (PID, cinemática).

**ROS 2** no es la matemática: es la tubería de software que conecta esos 4 bloques mediante mensajes.

---

## Plan práctico inicial (Python, sin hardware ni ROS 2 al principio)

- [ ] **Día 1 — Cinemática 2D (`SE(2)`):** modelo *unicycle* `(v, ω)`, rotaciones y transformaciones locales/globales.
- [ ] **Día 2 — Control (PID):** llevar un robot 2D hasta un objetivo sin oscilar ni pasarse de frenada.
- [ ] **Día 3 — Planificación (A\*):** mapa en cuadrícula con obstáculos y ruta más corta.
- [ ] **Día 4 — Estimación (Kalman / SLAM):** ruido, odometría con deriva y ajuste por mínimos cuadrados.

---

## Estructura del repo

```text
Robotics/
├── demos/
│   └── slam2d_poligonal.py   # SLAM 2D explicado como poligonal cerrada (MM.CC. / Gauss-Newton)
├── .gitignore
└── README.md
```

### Ejecutar la demo de SLAM 2D

Requisitos: `numpy`, `matplotlib`.

```bash
python demos/slam2d_poligonal.py
```

Genera la gráfica comparando la trayectoria real, la odometría con deriva, la trayectoria ajustada por mínimos cuadrados, los *loop closures* y las elipses de error `1σ` (escaladas `×5`).

---

## Conectar varios equipos al repo y a T3 Code

> **Nota importante:** GitHub sincroniza el **código y los archivos** entre equipos, pero **no** sincroniza el historial de chat de Antigravity. Si quieres compartir hilos y sesiones entre tu portátil, sobremesa y móvil, eso se gestiona desde **T3 Code** apuntando a este mismo repositorio.

### 1. Código en varios equipos (Git / GitHub)

En cualquier equipo nuevo:

```bash
git clone <URL_DE_TU_REPO>
cd Robotics
```

Flujo básico al cambiar de equipo:

```bash
git pull                 # bajar los últimos cambios
# ... trabajar ...
git add .
git commit -m "mensaje"
git push                 # subir cambios
```

### 2. Conectar equipos desde T3 Code

T3 Code (`pingdotgg/t3code`) ofrece tres formas de conectar distintos equipos al mismo entorno:

1. **T3 Connect (cuenta sincronizada):** inicia sesión con la misma cuenta en tus dispositivos y empareja el host con el resto de clientes (enlace/QR o aprobación desde CLI):
   ```bash
   t3 auth connect-device approve <code>
   ```
2. **Red local / Tailscale (LAN + QR):** útil si quieres conectar portátil, sobremesa y móvil dentro de tu red o tailnet:
   ```bash
   t3 up --lan
   t3 pair
   ```
   Escanea el QR desde el cliente para conectar.
3. **Entorno SSH (desde la app de escritorio):** si tienes un PC o servidor encendido siempre (p. ej. Linux), ve a:
   `Settings → Environments → Add environment → SSH`
   y pon tu alias/host (`usuario@host`). T3 Code gestiona el runtime en `~/.t3/runtime` y el reenvío de puertos automáticamente.

---

## Recursos recomendados

- **MATLAB Tech Talks (Brian Douglas):** intuición de *PID*, *Kalman Filters* y *SLAM*.
- **Articulated Robotics (Josh Newans):** arquitectura práctica de un robot móvil y ROS 2.
- **Cyrill Stachniss:** *5 Minutes with Cyrill* y su curso de **C++ moderno** orientado a visión por computador/robótica.
- **Por qué C++ y no Rust para empezar:** casi todo el ecosistema de robótica (ROS 2, Eigen, OpenCV, PCL, GTSAM, Ceres, g2o, PX4) sigue en C++ (+ Python). Aprender C++ moderno primero te abre la puerta real del sector y facilita saltar a Rust después.
