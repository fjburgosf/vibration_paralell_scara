# Experimental identification of posture- and amplitude-dependent dynamics in a five-bar robot

Datos crudos, scripts de análisis, resultados y figuras del artículo sobre la identificación dinámica de la etapa X-Y
(mecanismo de cinco barras) de un robot SCARA paralelo de 3 GDL con servomotores integrados STEP/DIR, medida con una
IMU (BNO055) y la cámara de un teléfono celular.

Autores del artículo: Isaias Lazaro Charry, Luna Valentina Niebles Gil y Francisco Javier Burgos Flórez
(Universidad Nacional de Colombia, Sede La Paz).

| Autor | GitHub |
|---|---|
| Isaias Lazaro Charry | [@ilazaro-ai](https://github.com/ilazaro-ai) |
| Luna Valentina Niebles Gil | [@lniebles13](https://github.com/lniebles13) |
| Francisco Javier Burgos Flórez | [@fjburgosf](https://github.com/fjburgosf) |

*English summary: raw logs, video-tracking files, the run table (`data/runs.csv`), the exclusion log and all analysis
scripts. `python scripts/run_all.py` regenerates the identification, ANOVA, paired comparisons and Figures 1–6 from the
raw data; the four complementary scripts reproduce the modal tracking, the robust statistics, the model sensitivity
checks and the video metrics reported in the article.*

## Estructura

```
├── README.md
├── requirements.txt       ← versiones de las librerías con que se probó
├── data/
│   ├── runs.csv           ← una fila por corrida (132): sesión, pase, orden, postura, nivel, fecha y hora, archivos, exclusión
│   ├── exclusions.csv     ← log de exclusiones (corrida completa o solo métricas de video) con motivo y acción
│   └── raw/
│       ├── S1 … S4/Lecturas/<corrida>/   ← imu.csv, telemetria.csv, info.json de cada corrida (app R5B Lab 0.4.1)
│       ├── video_tracking/               ← posición del marcador cuadro a cuadro (un CSV por video) y registro.txt
│       ├── frames/                       ← cuadro de video usado en la Fig. 2
│       └── bitacora.xlsx                 ← bitácora de laboratorio (original)
├── adquisicion/           ← firmware 1.3 (ESP32-S3) y app R5B Lab 0.4.1 con que se tomaron los datos
├── scripts/               ← análisis (ver tablas abajo); lib/ = modelo del robot y reconstrucción de video;
│                             video_tracking/ = seguimiento del marcador en los .mp4
├── results/               ← salidas numéricas (CSV/JSON) que generan los scripts
├── figures/               ← figuras del artículo (PNG a 600 dpi)
└── docs/
    ├── notas/             ← plan de pruebas y revisiones de las sesiones (registro histórico)
    ├── fotos/             ← fotografía del robot completo (Figura 1a)
    └── ensayos_opcionales.md
```

Los videos originales (.mp4, ~60 fps, 1080 × 1920) no están en el repositorio por su tamaño; se entregan a solicitud
del autor de correspondencia. `data/raw/video_tracking/` contiene todo lo que el análisis usa de ellos.

## Cómo correrlo

Requisitos: Python 3.11 o posterior (probado con 3.12 y 3.13) y las librerías de `requirements.txt`. El seguimiento del
marcador (`scripts/video_tracking/`, solo si se quiere rehacer desde los videos) necesita además `opencv-python`.

```bash
python -m venv .venv
.venv\Scripts\activate          # Windows  (Linux/macOS: source .venv/bin/activate)
pip install -r requirements.txt
python scripts/run_all.py       # todo: ~20 min. Para retomar: python scripts/run_all.py --desde 7
```

Todas las rutas son relativas a la raíz del repositorio (`scripts/rutas.py`). `run_all.py` fuerza UTF-8 en los
subprocesos, de modo que también corre en Windows sin cambios de configuración.

### Pipeline principal (`run_all.py`)

| Paso | Script | Qué hace | Salida |
|---|---|---|---|
| 0 | `video_tracking/` | (Previo, con los .mp4) seguimiento del marcador en cada video | `data/raw/video_tracking/*.csv` |
| 1–2 | `calibracion_video.py` | Calibración cinemática con video: 18 puntos de reposo por secuencia | `results/calib/` |
| 3 | `analisis_imu.py` | Ajuste de oscilación amortiguada en cada llegada a P (giro z); mediana por corrida; R² ≥ 0.85 | `imu_llegadas.csv`, `imu_corridas.csv` |
| 4 | `identificacion.py` | Identificación LM con ff libre (análisis de identificabilidad) | `identificacion.json` |
| 5 | `identificacion.py` con `FF_FIJO=0.5` | Identificación reportada: K₁, K₂, B₁, B₂, τ; DE por jacobiano y jackknife; ajuste en entrenamiento y prueba; modelo de inercia constante | `identificacion_ff0.5.json` |
| 6 | `perfiles.py` | Perfiles de costo de ff y τ; τ del modelo rígido elegido en entrenamiento | `perfiles.json` |
| 7 | `analisis_video.py` | Sincronización video ↔ corrida y respuesta libre en video | `video_llegadas.csv`, `video_corridas.csv` |
| 8 | `tray_video.py` | Error de posición en video de las trayectorias (modelo, inercia constante, rígido) | `tray_video.csv`, `tray_video_fallas.csv` |
| 9 | `modos.py` | Modos del modelo por postura, visibilidad en el giro y en el efector, carga de 100 g | `modos_modelo.json` |
| 10 | `estadistica.py` | ANOVA tipo III (log f_n y ζ; postura × nivel + sesión como bloque), IC95 % por celda, sensibilidad | `doe_anova.csv`, `doe_celdas.csv`, `doe_sensibilidad.csv` |
| 11 | `validacion.py` | Comparaciones pareadas en prueba: IC95 % de la diferencia y Wilcoxon | `validacion_pareada.csv` |
| 12 | `tabla_corridas.py` | Tabla de corridas y log de exclusiones | `data/runs.csv`, `data/exclusions.csv` |
| 13–18 | `fig1.py` … `fig6.py` | Figuras del artículo | `figures/` |

### Análisis complementarios (después de `run_all.py`)

| Script | Qué reproduce | Salida |
|---|---|---|
| `seguimiento_modal.py` | Ajuste de uno y dos modos por llegada (inicialización matrix pencil), BIC, Tabla 5 | `seguimiento_modal_llegadas.csv`, `seguimiento_modal_celdas.csv` |
| `estadistica_robusta.py` | Shapiro–Wilk, Brown–Forsythe, orden de ejecución como covariable, errores HC3 y permutaciones de Freedman–Lane (10 000) | `estadistica_robusta.csv` |
| `sensibilidad_modelo.py` | Regla de lecturas anómalas de la IMU; M(q), sus derivadas y J₃ sobre el estado simulado; bases de inercia constante (posturas A, B, C, D, promedio de entrenamiento y matriz óptima); centro de masa proximal e inercia de rotación ±20 %; validación separada en condiciones nuevas y repeticiones (≈15 min) | `sensibilidad_modelo.json` |
| `metricas_video.py` | RMSE de video centrado y sin centrar tras el registro espacial (≈10 min) | `metricas_video.csv` |
| `figura1_compuesta.py` | Figura 1 del artículo: fotografía del robot y esquema del mecanismo | `figures/fig1_robot_y_mecanismo.png` |

Módulos de apoyo: `indice.py` (índice de corridas, posturas, niveles, réplicas y reglas de exclusión), `imu_libre.py`
(detección de llegadas y ajuste), `video_lib.py` (carga y sincronización del video), `doe.py` (celdas y ANOVA),
`lib/modelo5b.py` (cinemática, M(q), simulación del servo), `lib/video_real.py` (rectificación y alineación del video),
`lib/identificar.py` (Levenberg–Marquardt), `lib/r5b/` (cinemática de la app, para el espacio de trabajo de la Fig. 1).

## Diccionario de `data/runs.csv`

| Columna | Significado |
|---|---|
| `run_id` | Fecha y hora de inicio de la corrida (reloj del PC); identifica la carpeta en `data/raw` |
| `session_folder` | S1 piloto y calibración (22 nov) · S2 bloque 1 del DOE (22 nov + repeticiones del 23 nov 15:38–15:42) · S3 bloque 2 (23 nov) · S4 diagnóstico (23 nov) |
| `doe_session` | Bloque del DOE (1 = S2, 2 = S3) |
| `pass`, `replicate` | Pase dentro de la sesión (1–2) y réplica del DOE (1–4) |
| `order_in_session` | Orden ejecutado dentro de la sesión (cronológico); el orden sorteado (semilla 20261122) está en `bitacora.xlsx` |
| `role` | `DOE`, `tap_test`, `validation_posture`, `trajectory_train`, `trajectory_test`, `payload_100g`, `payload_control_0g`, `locked_arms`, `pilot`, `pilot_tap`, `rest_noise`, `kinematic_calibration` |
| `posture`, `x_mm`, `y_mm` | Postura (A–D, V1, V2) y coordenadas comandadas |
| `level`, `delta_mm` | Nivel de excitación L1–L3 y Δ = 4 / 12 / 36 mm |
| `trajectory`, `vmax_mm_s`, `amax_mm_s2` | Trayectoria (C = cuadrado, O = círculo, velocidad/aceleración) |
| `payload_g` | Carga en el efector (100 g fijada con la garra y cinta) |
| `video_tracking_file`, `video_valid`, `video_exclusion_reason` | CSV de seguimiento asociado y si sus métricas de video se usan |
| `excluded`, `exclusion_reason` | Exclusión de la corrida completa (todos los sensores) |
| `fn_gyro_hz`, `zeta_gyro` | f_n y ζ de la corrida (mediana de llegadas), cuando aplica |

## Notas metodológicas

- **División entrenamiento/validación.** Fijada en el plan de pruebas del 22 nov, antes de tomar los datos
  (`docs/notas/plan_de_pruebas.md`): se ajusta con los cuadrados 100/1000 y 200/2000 de la sesión S2 y las otras 20
  trayectorias quedan para validación. K, B y τ se ajustan solo con las 4 corridas de entrenamiento; el retardo del
  modelo rígido (85 ms) se elige en una malla solo con entrenamiento.
- **ff = 0.5.** Valor del driver (P02-03); el perfil de costo en entrenamiento es plano (+10 % entre 0 y 1). El ajuste
  en validación es 76.1 % con ff libre y 76.0 % con ff fijo.
- **Umbral de sincronización de 0.75.** Se aplica solo a la respuesta libre en video. Se fijó tras ver la distribución
  de r (73 corridas): una corrida en 0.40 y la siguiente en 0.77. Las trayectorias de validación se sincronizan con el
  giróscopo y se registran al contorno comandado; ninguno de los dos pasos usa el modelo dinámico.
- **Rectificación del video.** Una transformación proyectiva de 5 parámetros por video, ajustada sobre los cuadros
  menos borrosos para que el cuadro de 20 mm conserve lados y diagonales (error 0.12 mm RMS), seguida de giro,
  traslación y espejo. La distorsión de la lente no se modela; su efecto en posiciones queda acotado por el residuo de
  la calibración con 18 puntos (1.15–1.17 mm RMS).
- **Error de video de las trayectorias.** RMSE tras el registro espacial y restando el desplazamiento medio de cada
  corrida (centrado); `metricas_video.py` da también el valor sin centrar. No es un error absoluto de posicionamiento.
- **Exclusiones.** Siete registros fuera de todos los análisis y ocho que solo pierden las métricas de video
  (`data/exclusions.csv`). El círculo de las 16:15:55 se excluyó de las métricas de video tras calcularlas (los tres
  modelos dan ≈58 mm, falla de alineación); con él incluido la conclusión no cambia.
- **Visibilidad modal.** |J₃·v| / ‖v‖, con v la parte articular del vector propio y J₃ la fila del jacobiano del ángulo
  absoluto del distal derecho (lo que mide el giróscopo).
- **Predicción con 100 g.** Registrada el 23 nov a las 17:40, antes de la sesión S4, con el modelo previo
  K = diag(1.335, 0.865) N·m/rad: razón de frecuencias 0.952 en A y 0.919 en D, aplicada en la Fig. 6b a la media DOE L2.
- **IMU.** BNO055 en modo de fusión IMU (magnetómetro apagado), 100 Hz. Las lecturas con |a| imposible (< 2 o > 40 m/s²)
  se reemplazan por la anterior; no hubo ninguna en las trayectorias.

## Ensayos complementarios

Ver `docs/ensayos_opcionales.md`: golpe con los servos apagados y los brazos libres, golpe con los brazos sujetos y los
servos activos, y latencia del comando al movimiento.
