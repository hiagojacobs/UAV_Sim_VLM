# Flujo de Misión (VLM Rules)

El dron ejecuta 4 targets secuenciales, navegando por QR codes en el suelo:

```
         ┌─────────┐     ┌──────────┐     ┌──────────┐     ┌──────────┐
         │ T1      │     │ T2       │     │ T3       │     │ T4       │
TAKEOFF─►│Delivery │────►│Tower     │────►│Building  │────►│Return    │──►LAND
         │(aterriza│     │(approach │     │(approach │     │to H      │
         │ + entrega)    │ + órbita)│     │ + órbita)│     │(centra   │
         └─────────┘     └──────────┘     └──────────┘     │ + land)  │
                                                           └──────────┘
```

## Target Details

| Target | Misión | Acción | Scoring |
|--------|--------|--------|---------|
| T1 | Delivery | Centrar sobre cruz roja, hover-release a 0.5m o aterrizar, liberar paquete (gripper), despegar | +5 (dist<20cm), +3 (dist<50cm) |
| T2 | Tower Inspection | Avanzar hacia torre, orbitar (arco configurable, default 220°) leyendo 3 QR de aisladores con cámara frontal | +2 por QR `INSUL_*` leído (max 3) |
| T3 | Building Scan | Avanzar hacia edificio, orbitar (arco configurable, default 220°) leyendo QR de víctimas con cámara frontal | +2 por QR `VICTIM:*` leído |
| T4 | Return & Land | Retorno por cruces inversos, centrar sobre H marker, alinear heading, aterrizar | +2 en pad, -0.5 fuera |

## Mission 1: Delivery + Gripper (Package Release)

Al llegar al QR del cruce T1, el dron centra visualmente sobre la cruz roja y entrega el paquete. Hay dos modos:

### Modo Hover-release (`delivery_hover_release: true`)

El dron desciende a 0.5m sin aterrizar, libera el paquete y sube directamente. No requiere re-armar. Recomendado para dron real.

```
CENTERING_ON_T1 ──► HOVERING_OVER_T1 ──► RELEASING_PACKAGE ──► RESUMING_AFTER_DELIVERY
                    (descenso a 0.5m)     (si gripper_enabled)    (climb directo, sin re-arm)
```

### Modo aterrizaje completo (`delivery_hover_release: false`)

```
CENTERING_ON_T1 ──► LANDING_T1 ──┬──► RELEASING_PACKAGE ──► RESUMING_AFTER_DELIVERY
                                  │    (gripper_enabled=true)
                                  │    ├─ opening  (MAV_CMD, espera 2.5s)
                                  │    ├─ confirming (espera 1.5s)
                                  │    └─ closing  (cierra servo, espera 1s)
                                  │
                                  └──► RESUMING_AFTER_DELIVERY
                                       (gripper_enabled=false, flujo sin gripper)
```

### Simulación (SITL): Paquete Visual + Drop

En simulación, el paquete es un link visual (`package_link`) integrado en el modelo del dron `x500_vlm`. Al entrar en `RELEASING_PACKAGE`:

1. Se spawna un modelo dinámico `dropped_package` en la posición actual del dron via `gz service /world/vlm_arena/create`
2. El modelo dinámico cae por gravedad hasta el suelo (tiene collision)
3. Se intenta remover `package_link` del dron via `gz service /world/vlm_arena/remove`

Para misiones individuales 2/3/4 (sin delivery), `package_link` se remueve del dron al inicio.

El modelo del paquete dinámico (`delivery_package`) está en `uav_simulator/models/delivery_package/` (8x8x3cm, 80g, cruz roja, gancho).

### Hardware Real

Ver [gripper_hardware.md](gripper_hardware.md) para detalles del hardware y configuración del servo.

## Mission 2/3: Approach + Orbit

Al llegar al QR del cruce (T2 o T3), el dron:
1. **Approach**: Avanza N metros en la dirección de su yaw actual (hacia la torre/edificio)
2. **Orbit**: Inicia una órbita parcial o completa alrededor de su posición actual, mirando siempre al centro
3. Durante la órbita, la cámara frontal lee QR codes pegados en la estructura
4. Los QR escaneados por la cámara frontal se guardan en el log de inspección (`~/vlm_logs/inspection_qrs.log`)

```
     QR cruce ─── approach (3m) ──── ● centro órbita
     (suelo)                         │
                               ╭─────┼─────╮
                             ╱       │       ╲
                            │    🗼 torre     │  radio = 2m (SITL)
                            │                 │  radio = 1.5m (real)
                             ╲               ╱
                               ╰─────────────╯
```

### Arco de Inspección (`tower_inspect_arc_degrees`)

El ángulo de órbita es configurable. Valores comunes:

| Valor | Comportamiento |
|-------|---------------|
| `360.0` | Círculo completo alrededor del objetivo |
| `220.0` | Arco frontal extendido (default, evita colisión con cables/paredes traseras) |
| `180.0` | Medio círculo frontal |

### Log de QRs de Inspección

Los QR codes leídos durante la inspección se escriben en `~/vlm_logs/inspection_qrs.log`:

```
2026-03-06 12:59:48 | Tower T2 | QRs found: 3 - INSUL_A - INSUL_B - INSUL_C
2026-03-06 13:01:09 | Building T3 | QRs found: 2 - VICTIM:Adult:Floor1 - VICTIM:Adult:Floor3
```

## Navigation QR Format

Cada QR en el suelo codifica: `DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET`

- `DIR_Tn`: Dirección cardinal (N/E/S/W) para llegar al target n
- `TARGET`: 0 = cruce normal, 1-4 = ubicación del target

Ejemplo: `N,E,S,W,0` → cruce normal, ir al Norte para T1, Este para T2, etc.
Ejemplo: `N,E,S,W,2` → este cruce ES el Target 2 (torre eléctrica)

### QR Fallback (sin QR targets)

En la competencia real de VLM los QR de target (`qr_t1`...`qr_t4`) no existen en el suelo. El sistema tiene un fallback configurable:

- **`qr_fallback_enabled: true`**: Cuando el dron llega a la proximidad de un target conocido (radio `qr_fallback_target_radius`, default 1.5m), se considera "llegado" sin necesidad de leer un QR.
- **`qr_fallback_enabled: false`**: El dron navega por line following puro sin buscar QR targets.

Los QR de navegación en cruces (`N,E,S,W,TARGET`) siguen funcionando normalmente en ambos modos.

## Obstacle Avoidance (Gates)

El dron maneja dos tipos de gates durante la navegación:

| Color | Acción | Estados |
|-------|--------|---------|
| **Amarillo** | Fly-through: desciende, centra lateralmente, pasa por el hueco | approaching → passing → clearing |
| **Rojo** | Fly-over: sube `gate_fly_over_extra_alt` sobre la gate y pasa por encima | approaching → passing → clearing |

La evasión por profundidad (`depth_avoidance_node`) complementa la detección de color, activándose cuando hay obstáculos cercanos en la cámara de profundidad. No sube cuando hay una gate amarilla en fase approaching.

## Estados de la Máquina de Estados

| Estado | Descripción |
|--------|-------------|
| `IDLE` | Esperando inicio de misión |
| `WAITING_FOR_FCU` | Esperando conexión MAVROS |
| `EKF_STABILIZATION` | Esperando estabilización del EKF |
| `ARMING` | Armando motores |
| `TAKEOFF` | Despegue |
| `STREAMING_FOR_OFFBOARD` | Enviando setpoints previos a OFFBOARD |
| `SWITCHING_TO_OFFBOARD` | Cambiando a modo OFFBOARD |
| `FLYING_TO_CROSSROAD` | Navegación activa (line following) |
| `CENTERING_ON_T1` | Centrado visual sobre cruz roja T1 |
| `HOVERING_OVER_T1` | Descenso a 0.5m para hover-release (si `delivery_hover_release=true`) |
| `LANDING_T1` | Aterrizaje sobre T1 (si `delivery_hover_release=false`) |
| `RELEASING_PACKAGE` | Apertura de gripper, liberación del paquete, cierre (si `gripper_enabled`) |
| `RESUMING_AFTER_DELIVERY` | Climb + resume (hover-release) o re-arm + takeoff (landing) |
| `APPROACHING_TOWER` | Avance hacia torre antes de orbitar |
| `INSPECTING_TOWER` | Órbita alrededor de torre (30-45s) |
| `RETURNING_FROM_TOWER` | Retorno al cruce pre-approach (evita colisión con torre) |
| `APPROACHING_BUILDING` | Avance hacia edificio antes de orbitar |
| `SCANNING_BUILDING` | Órbita alrededor de edificio (30-45s) |
| `RETURNING_FROM_BUILDING` | Retorno al cruce pre-approach (evita colisión con edificio) |
| `RETURN_TO_H` | Retorno al landing pad |
| `CENTERING_ON_H` | Centrado sobre H marker |
| `ALIGNING_FOR_TAKEOFF` | Giro al heading de takeoff antes de aterrizar |
| `LANDING` | Aterrizaje final |
| `SAFETY_LAND` | **RC override**: aterrizaje inmediato (AUTO.LAND), prioridad máxima |
| `SAFETY_RTL` | **RC override**: retorno al punto de takeoff + landing |

## RC Safety Switch (Override de Emergencia)

El piloto puede activar un switch en su control RC para forzar el aterrizaje o retorno, con prioridad sobre cualquier otro estado:

```
Prioridad (alta → baja):
  1. RC SAFETY LAND   (CH7 > 1500)  → AUTO.LAND inmediato
  2. RC SAFETY RTL    (CH8 > 1500)  → volver al punto de takeoff y aterrizar
  3. Batería baja                   → AUTO.LAND
  4. Pose timeout                   → AUTO.LAND
  5. Misión normal
```

- **LAND** activa `AUTO.LAND` de PX4 (desciende en posición actual)
- **RTL** navega en OFFBOARD al punto de takeoff (guardado al armar), luego `AUTO.LAND`
- Si se activa LAND durante RTL, aterriza inmediatamente (LAND > RTL)
- Es irreversible: una vez activado, el dron no retoma la misión

## Scoring (VLM Rules FA-3 / FA-7)

| Categoría | Puntos | Ka |
|-----------|--------|----|
| Navigation | +3 por destino alcanzado, -1 por penalización | 9 |
| Gates | +2 por gate pasado correctamente, -0.5 por colisión | 9 |
| Delivery | +5 (dist < 20cm), +3 (dist < 50cm) | 9 |
| Tower QR | +2 por QR `INSUL_*` leído (max 3: A, B, C) | 9 |
| Building QR | +2 por QR `VICTIM:*` leído | 9 |
| Landing | +2 en pad, -0.5 fuera de pad | 9 |

Fórmula: `Total = Σ(Si × Kai)`

El score se publica en `/vlm/score` como JSON y se muestra en el debug overlay.

## Mensaje de Sistema Listo

Cuando todos los nodos están activos y el EKF se ha estabilizado, la consola muestra:

```
╔══════════════════════════════════════════════════════╗
║           VLM MISSION SYSTEM — READY               ║
╚══════════════════════════════════════════════════════╝
```

A partir de ese momento se pueden enviar comandos de inicio de misión.
