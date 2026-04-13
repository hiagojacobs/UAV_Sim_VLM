# Modos de Vuelo PX4 (Pixhawk 6X)

La Pixhawk 6X ejecuta firmware **PX4** y soporta todos los modos de vuelo para multicópteros. Los modos se dividen en tres categorías: **manuales fáciles**, **manuales acrobáticos** y **autónomos**.

## Modos Manuales - Fáciles

| Modo | Descripción | Requiere GPS | Nivel de asistencia |
|------|-------------|:------------:|:-------------------:|
| **Position** | El más seguro. Los sticks controlan aceleración horizontal. Al soltar sticks, frena activamente y mantiene posición 3D contra el viento. | Sí | Máxima |
| **Position Slow** (PX4 v1.15+) | Idéntico a Position pero con velocidades y tasa de yaw limitadas. Ideal para volar cerca de obstáculos o cumplir regulaciones de baja velocidad. Límites configurables por parámetros, RC o MAVLink. | Sí | Máxima (limitada) |
| **Altitude** | Mantiene altitud al soltar sticks, pero no frena horizontalmente: el dron deriva con el viento/inercia. | No | Alta |
| **Altitude Cruise** (nuevo) | Similar a Altitude, pero al soltar los sticks de roll/pitch el dron **no se nivela** sino que mantiene el ángulo de inclinación actual, avanzando a velocidad constante. Pensado para vuelos de larga distancia. | No | Alta |
| **Stabilized / Manual** | Solo estabiliza la orientación (nivel horizontal). No mantiene altitud ni posición. El dron se mueve con inercia y viento. | No | Básica |

## Modo Manual - Acrobático

| Modo | Descripción |
|------|-------------|
| **Acro** | Control directo de tasas de rotación (roll/pitch/yaw rate). Al soltar sticks, deja de rotar pero no se estabiliza. Para maniobras acrobáticas como loops y rolls. Sin protección de ángulo ni altitud. |

## Modos Autónomos

| Modo | Descripción | Requiere GPS |
|------|-------------|:------------:|
| **Offboard** | El vehículo obedece setpoints de posición, velocidad, aceleración o actitud enviados por un computador externo vía MAVLink o ROS 2. Requiere señal de "proof of life" a mínimo 2 Hz. | No (necesita estimación de pose, puede ser VIO) |
| **Mission** | Ejecuta un plan de vuelo pre-cargado con waypoints. | Sí |
| **Return** | Asciende a altitud segura, vuela hacia home/rally point y aterriza. | Sí |
| **Hold** | Se detiene y mantiene posición 3D actual, estabilizándose contra el viento. | Sí |
| **Takeoff** | Despega verticalmente a una altitud configurada y luego cambia a Hold. | Sí |
| **Land** | Aterriza inmediatamente en la posición actual. | No |
| **Follow Me** | Sigue un beacon (típicamente un celular/GCS) que transmite su posición. Opcionalmente se controla la posición relativa con RC. | Sí |
| **Orbit** | El dron vuela en círculos alrededor de un punto central, siempre apuntando hacia el centro. Radio, velocidad y dirección se controlan opcionalmente por RC. | Sí |

## Modos Nuevos en Detalle

### Position Slow (PX4 v1.15+)

Especialmente relevante para vuelo indoor o cerca de obstáculos. Permite reducir la velocidad máxima del dron mientras mantienes el comportamiento de Position mode:

| Parámetro | Position mode | Position Slow | Descripción |
|-----------|:-------------:|:-------------:|-------------|
| Vel. horizontal | 10 m/s | 3 m/s | `MC_SLOW_DEF_HVEL` |
| Vel. vertical | 3 m/s subida | 1 m/s | `MC_SLOW_DEF_VVEL` |
| Tasa de yaw | 150 °/s | 45 °/s | `MC_SLOW_DEF_YAWR` |

Los límites se pueden ajustar de tres formas (en orden de prioridad):
1. **RC**: Mapear una perilla/slider del RC a un canal auxiliar (`MC_SLOW_MAP_HVEL`)
2. **MAVLink**: Enviar `SET_VELOCITY_LIMITS` desde un companion computer
3. **Parámetros**: `MC_SLOW_DEF_HVEL`, `MC_SLOW_DEF_VVEL`, `MC_SLOW_DEF_YAWR`

### Altitude Cruise

Pensado para vuelos largos. La diferencia clave con Altitude:

- En **Altitude**: al soltar sticks, el dron se nivela (inclinación = 0) y desacelera por resistencia del aire
- En **Altitude Cruise**: al soltar sticks, el dron **mantiene la inclinación actual** y sigue avanzando a velocidad constante

Permite desactivar el failsafe de pérdida de RC (`COM_RCL_EXCEPT`), haciendo que el dron continúe su trayectoria si se pierde la señal del control.

Parámetros relevantes:

| Parámetro | Descripción |
|-----------|-------------|
| `COM_RCL_EXCEPT` | Desactivar failsafe de RC para Altitude Cruise |
| `NAV_DLL_ACT` | Acción de failsafe de data link (recomendado si se desactiva RC failsafe) |
| `MPC_MAN_TILT_MAX` | Ángulo máximo de inclinación. A deflexión máxima del stick, tarda 0.5s en llegar. |

## Modo OFFBOARD (usado por VLM Mission)

El modo **OFFBOARD** es el que usa el paquete `vlm_mission` para control autónomo completo. Características:

- **No requiere GPS**: Solo necesita una estimación de pose válida (VIO simulada o real con ZED Mini)
- **Proof of life**: PX4 requiere recibir setpoints a mínimo 2 Hz o activa failsafe
- **Activación**: Vía MAVROS con `mavros/set_mode` a `OFFBOARD`
- **RC override**: Si el piloto mueve los sticks durante OFFBOARD, PX4 cambia a Position mode (seguridad)

### Setpoints soportados en OFFBOARD

| Tipo de setpoint | Topic MAVROS | Descripción |
|------------------|-------------|-------------|
| Posición | `/mavros/setpoint_position/local` | Ir a coordenada (x,y,z) en frame local |
| Velocidad | `/mavros/setpoint_velocity/cmd_vel_unstamped` | Velocidad lineal y angular |
| Aceleración | `/mavros/setpoint_raw/local` | Aceleración + actitud |
| Actitud | `/mavros/setpoint_raw/attitude` | Orientación (quaternion) + thrust |

El paquete `vlm_mission` usa principalmente **posición** (para hover, landing, orbit) y **velocidad** (para line following, gate avoidance).

### Flujo de activación OFFBOARD

```
1. Publicar setpoints a 20Hz          ← stream_setpoints() en mission_manager
   (/mavros/setpoint_position/local)
            │
2. Esperar ~2.5 segundos              ← STREAMING_FOR_OFFBOARD state
   (PX4 necesita ver setpoints antes de aceptar OFFBOARD)
            │
3. Enviar SetMode("OFFBOARD")         ← request_mode("OFFBOARD")
   (/mavros/set_mode)
            │
4. PX4 acepta OFFBOARD                ← SWITCHING_TO_OFFBOARD state
   (drone_state.mode == "OFFBOARD")
            │
5. El dron obedece los setpoints      ← FLYING_TO_CROSSROAD, etc.
```

## Modos útiles como fallback/seguridad

| Modo | Uso como fallback |
|------|-------------------|
| **Hold** | Pausar la misión: el dron se queda flotando en su posición |
| **Land** | Aterrizaje de emergencia en la posición actual |
| **Return** | Retorno automático a home (requiere GPS, no aplica indoor) |
| **Position Slow** | Control manual con velocidad limitada para pruebas |
| **Stabilized** | Control manual básico si Position no está disponible |

## Cambio de Modos

Los modos se pueden cambiar de tres formas:
1. **RC**: Switches mapeados en QGroundControl (Flight Mode Configuration)
2. **GCS**: Desde QGroundControl directamente
3. **MAVLink/MAVROS**: Programáticamente (`ros2 service call /mavros/set_mode`)

### Configuración de modos en RC (QGroundControl)

```
QGroundControl > Vehicle Setup > Flight Modes

┌──────────────────────────────────────────────┐
│  Flight Mode Channel: [Channel 5 ▼]         │
│                                              │
│  Switch Position 1: [ Position    ▼]         │
│  Switch Position 2: [ Altitude    ▼]         │
│  Switch Position 3: [ Stabilized  ▼]         │
│  Switch Position 4: [ Position Slow ▼]       │
│  Switch Position 5: [ ---         ▼]         │
│  Switch Position 6: [ ---         ▼]         │
│                                              │
│  Emergency:                                  │
│  Return Switch:     [Channel 7 ▼]            │
│  Kill Switch:       [Channel 8 ▼]            │
│  Offboard Switch:   [Not assigned ▼]         │
└──────────────────────────────────────────────┘
```

Se recomienda configurar al menos:
- **Position mode**: En una posición del switch (el más seguro para control manual)
- **Return mode**: En un switch dedicado (retorno seguro en cualquier momento)
- **Kill switch**: En un switch de emergencia (corta motores inmediatamente)

## Parámetros PX4 Clave para Vuelo Indoor

Para vuelo indoor sin GPS (como VLM), estos parámetros son esenciales:

| Parámetro | Valor | Descripción |
|-----------|-------|-------------|
| `EKF2_EV_CTRL` | 15 | Habilitar fusión de Visual Odometry (pos + vel + yaw) |
| `EKF2_HGT_REF` | 3 (Vision) | Fuente de referencia de altura = visión |
| `EKF2_GPS_CTRL` | 0 | Deshabilitar GPS |
| `COM_ARM_WO_GPS` | 1 | Permitir arming sin GPS |
| `COM_RC_IN_MODE` | 1 | Permitir arming sin RC |
| `MPC_ALT_MODE` | 0 | Altitude hold basado en estimación (no barométrico) |
| `COM_RCL_EXCEPT` | 4 | Excepciones de failsafe RC (bit 2 = OFFBOARD) |

## Referencias

- [PX4 Flight Modes (Multicopter)](https://docs.px4.io/main/en/flight_modes_mc/)
- [Offboard Mode](https://docs.px4.io/main/en/flight_modes_mc/offboard)
- [Position Slow Mode](https://docs.px4.io/main/en/flight_modes_mc/position_slow)
- [Altitude Cruise Mode](https://docs.px4.io/main/en/flight_modes_mc/altitude_cruise)
- [Holybro Pixhawk 6X](https://docs.px4.io/main/en/flight_controller/pixhawk6x)
