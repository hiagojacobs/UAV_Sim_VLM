# Flujo de Misión (Reglas DRP)

El Desafio de Robótica PETROBRAS tiene 4 fases. Cada fase se ejecuta individualmente (seleccionada con `active_phase`). El dron siempre arranca desde la base costeira y debe regresar a ella al finalizar.

## Flujo General

```
IDLE
  │
  │  ◄── auto_start: true (SITL)
  │  ◄── /petrobras/mission_start (HITL/Real)
  │  ◄── /petrobras/phase_N_start (override fase)
  │
  ▼
STARTUP (arm → takeoff → offboard → altitude)
  │
  ▼
┌──────────────────────────────────────┐
│  FASE ACTIVA (1, 2, 3, o 4)         │
│  según active_phase o phase_N_start │
└──────────────────────────────────────┘
  │
  ▼
RETURNING_TO_COASTAL
  │
  ▼
LANDING en base costeira
  │
  ▼
IDLE (misión completa)
```

### Modos de inicio

| Modo | Mecanismo | Cuándo |
|------|-----------|--------|
| **Automático** | `auto_start: true` en YAML | SITL — arranca al lanzar los nodos |
| **Manual general** | `ros2 topic pub --once /petrobras/mission_start ...` | HITL/Real — usa `active_phase` del YAML |
| **Manual por fase** | `ros2 topic pub --once /petrobras/phase_N_start ...` | HITL/Real — override de `active_phase` |

## Fase 1 — Localización y Mapeamento

Con `use_mapping: true` (default), el sistema primero mapea las bases autónomamente antes de visitarlas. Ver [mapping.md](mapping.md) para la guía completa.

```
         ┌── use_mapping: true ──────────────────────┐
         │                                            │
PHASE1_MAPPING                                        │
  │  base_mapper vuela patrón serpentina             │
  │  detecta y confirma posiciones de bases          │
  │  guarda mapa en ~/petrobras_logs/base_map.json   │
  │                                                   │
  │  mapping/complete = true                          │
  ▼                                                   │
         └── use_mapping: false (o mapa ya existe) ──┘
                           │
                           ▼
PHASE1_NAVIGATE_TO_BASE ──► PHASE1_HOVERING_OVER_BASE (2s)
                                      │
                                      ▼
                           PHASE1_DESCENDING_TO_BASE
                                      │
                                      ▼ (nav/landed)
                           PHASE1_LANDED_ON_BASE (3s)
                                      │
                                      ▼
                           PHASE1_TAKEOFF_FROM_BASE
                                      │
                                      ▼ (altitude OK)
                            ¿más bases? ─── Sí ──► PHASE1_NAVIGATE_TO_BASE
                                │                   (siguiente base)
                                No
                                │
                                ▼
                         RETURNING_TO_COASTAL
```

**Fuentes de posiciones de bases (por prioridad):**
1. Archivo de mapa (`~/petrobras_logs/base_map.json`) — si existe, salta el mapeo
2. Mapeo en vivo — si `use_mapping: true` y no hay archivo
3. Posiciones del YAML — fallback si mapeo no encuentra bases

**Scoring DRP:**
- +10 por base visitada (toque con cualquier parte)
- -3 por visita repetida
- 2x si regresa a base costeira autónomamente (si puntuación positiva)

## Fase 2 — Inspección de Oleoduto

```
PHASE2_NAVIGATE_TO_PIPELINE ──► PHASE2_FOLLOWING_PIPELINE
                                         │
                        ┌───── sensor rojo detectado
                        ▼                │
              PHASE2_SENSOR_DETECTED     │ (hasta llegar al final del oleoduto)
                   (3s hover)            │
                        │                ▼
                        ▼         RETURNING_TO_COASTAL
              PHASE2_SIGNALING_DEFECT
                   (10s señal)
                        │
                        ▼
              PHASE2_FOLLOWING_PIPELINE (continúa)
```

**Scoring DRP:**
- +10 por sensor rojo detectado correctamente
- -3 por detección repetida del mismo sensor
- -5 por falso positivo (verde detectado como rojo)
- 2x si regresa autónomamente

## Fase 3 — Mantenimiento de Gas CH4

```
PHASE3_NAVIGATE_TO_BASE ──► PHASE3_HOVERING_OVER_DISPLAY (2s)
                                         │
                                         ▼
                              PHASE3_READING_GAS
                              (espera display/gas_value, timeout 30s)
                                         │
                                         ▼
                              PHASE3_SIGNALING_GAS
                              (CONFORME verde o NAO_CONFORME rojo, 10s)
                                         │
                                         ▼
                              PHASE3_WAITING_FOR_ZERO
                              (espera mínimo 30s según reglas)
                                         │
                                         ▼
                              PHASE3_READING_ZERO
                              (espera display/zero_value, timeout 90s)
                                         │
                                         ▼
                              PHASE3_SIGNALING_ZERO
                              (CONFORME verde o NAO_CONFORME rojo, 10s)
                                         │
                                         ▼
                              RETURNING_TO_COASTAL
```

**Conformidad:**
- Gas: 45% ≤ valor ≤ 55% → CONFORME
- ZERO: -5% ≤ valor ≤ 5% → CONFORME

**Scoring DRP:**
- +10 por detectar existencia del mostrador
- +10 por indicación correcta del porcentaje de gas
- +10 por indicación correcta del ajuste de ZERO
- Timeout gas: 30s desde detección → 0 puntos en gas y ZERO
- Timeout ZERO: 90s desde indicación de gas → 0 puntos en ZERO
- 2x si señaliza correctamente todos los mostradores y regresa autónomamente

## Fase 4 — Transporte de Equipos

```
PHASE4_NAVIGATE_TO_BASE ──► PHASE4_HOVERING_OVER_PACKAGE
                                         │
                            package QR leído (destino A-E)
                                         │
                                         ▼
                              PHASE4_PICKING_UP
                              (gripper close, espera confirmación)
                                         │
                                         ▼ (package/picked_up)
                              PHASE4_NAVIGATE_TO_DEST
                              (vuela a base destino)
                                         │
                                         ▼ (nav/reached_waypoint)
                              PHASE4_DELIVERING
                              (gripper open, 3s)
                                         │
                                         ▼
                              RETURNING_TO_COASTAL
```

**Mapping destino QR → base:**

| Letra | Base | Posición |
|-------|------|----------|
| A | Base Terrestre 1 | (-1.5, 3.0) |
| B | Base Terrestre 2 | (0.0, 2.0) |
| C | Base Terrestre 3 | (3.0, 3.0) |
| D | Plataforma Suspensa 1 | (-2.0, 1.0) |
| E | Plataforma Suspensa 2 | (2.0, -3.0) |

> Si se ejecutó el mapeo autónomo (Fase 1), las posiciones mapeadas reemplazan a estas por matching de proximidad.

**Scoring DRP:**
- +10 por paquete detectado
- +10 por recoger paquete (erguir implica detectado = 20 total)
- +10 por entrega en base correcta
- -5 por paquete caído/soltado fuera de base correcta
- 2x si regresa autónomamente

## Estados de la Máquina de Estados

### Startup (reutilizado de vlm_mission)

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Esperando señal de inicio (`auto_start`, `/mission_start`, o `/phase_N_start`) |
| `WAITING_FOR_FCU` | Esperando conexión MAVROS |
| `WAITING_FOR_POSITION_OK` | Esperando estimación de posición local |
| `EKF_STABILIZATION` | Esperando estabilización EKF (12s) |
| `ARMING` | Armando motores |
| `WAITING_FOR_ARM_STABILITY` | Breve pausa post-arm (1s) |
| `TAKEOFF` | Configurar setpoint de takeoff |
| `STREAMING_FOR_OFFBOARD` | Streaming setpoints para PX4 (2.5s) |
| `SWITCHING_TO_OFFBOARD` | Cambiando a modo OFFBOARD |
| `WAITING_FOR_ALTITUDE` | Esperando alcanzar altitud de crucero |

### Fase 1

| Estado | Descripción |
|--------|-------------|
| `PHASE1_MAPPING` | Mapeo autónomo: base_mapper vuela patrón serpentina y descubre bases |
| `PHASE1_NAVIGATE_TO_BASE` | Volando hacia una base |
| `PHASE1_HOVERING_OVER_BASE` | Hovering 2s sobre la base |
| `PHASE1_DESCENDING_TO_BASE` | Descendiendo para aterrizar |
| `PHASE1_LANDED_ON_BASE` | En la base, esperando 3s |
| `PHASE1_TAKEOFF_FROM_BASE` | Subiendo de la base |

### Fase 2

| Estado | Descripción |
|--------|-------------|
| `PHASE2_NAVIGATE_TO_PIPELINE` | Volando al inicio del oleoduto |
| `PHASE2_FOLLOWING_PIPELINE` | Siguiendo oleoduto con corrección lateral |
| `PHASE2_SENSOR_DETECTED` | Sensor rojo detectado, hover 3s |
| `PHASE2_SIGNALING_DEFECT` | Señalizando defecto (10s) |

### Fase 3

| Estado | Descripción |
|--------|-------------|
| `PHASE3_NAVIGATE_TO_BASE` | Volando a base con display |
| `PHASE3_HOVERING_OVER_DISPLAY` | Hover 2s sobre display |
| `PHASE3_READING_GAS` | Leyendo valor de gas (timeout 30s) |
| `PHASE3_SIGNALING_GAS` | Señalizando conformidad gas (10s) |
| `PHASE3_WAITING_FOR_ZERO` | Esperando período (min 30s) |
| `PHASE3_READING_ZERO` | Leyendo valor ZERO (timeout 90s) |
| `PHASE3_SIGNALING_ZERO` | Señalizando conformidad ZERO (10s) |

### Fase 4

| Estado | Descripción |
|--------|-------------|
| `PHASE4_NAVIGATE_TO_BASE` | Volando a base con paquete |
| `PHASE4_HOVERING_OVER_PACKAGE` | Hover, detectando paquete + QR |
| `PHASE4_PICKING_UP` | Recogiendo paquete (gripper close) |
| `PHASE4_NAVIGATE_TO_DEST` | Transportando a base destino |
| `PHASE4_DELIVERING` | Entregando paquete (gripper open) |

### Comunes

| Estado | Descripción |
|--------|-------------|
| `RETURNING_TO_COASTAL` | Regresando a base costeira |
| `LANDING` | Aterrizando en base costeira |
| `SAFETY_LAND` | Aterrizaje de emergencia (AUTO.LAND) |

## Topics de Comunicación entre Nodos

```
Manager ──/petrobras/nav_command──► Nav
Manager ──/petrobras/phase_command──► Vision, Display, Package, BaseMapper
Nav ──/petrobras/nav/reached_waypoint──► Manager, BaseMapper
Nav ──/petrobras/nav/landed──► Manager
Vision ──/petrobras/vision/base_centroid──► BaseMapper
Vision ──/petrobras/vision/sensor_detected──► Manager
Vision ──/petrobras/vision/pipeline_offset──► Nav
Vision ──/petrobras/vision/base_offset──► Nav
BaseMapper ──/petrobras/base_map──► Manager
BaseMapper ──/petrobras/mapping/complete──► Manager
BaseMapper ──/petrobras/nav_command──► Nav
Display ──/petrobras/display/gas_value──► Manager
Display ──/petrobras/display/zero_value──► Manager
Package ──/petrobras/package/destination──► Manager
Package ──/petrobras/package/picked_up──► Manager
Package ──/petrobras/package/delivered──► Manager
```
