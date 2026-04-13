# Hardware: Gripper para Liberación de Paquete

Guía completa para construir, cablear, configurar y probar el mecanismo de liberación de paquete para la misión de delivery (T1).

## Simulación (SITL)

En simulación, el paquete no requiere hardware físico. El mecanismo funciona así:

1. **Paquete integrado en el dron**: El modelo `x500_vlm` incluye un link visual `package_link` que muestra el paquete colgando debajo del dron (offset Z=-0.025m respecto a `base_link`).
2. **Drop en `RELEASING_PACKAGE`**: `mission_manager_node` llama a `_sim_drop_package()`:
   - Spawna un modelo dinámico `dropped_package` en la posición actual del dron via `gz service /world/vlm_arena/create`
   - El modelo tiene collision y masa (80g), cae por gravedad
   - Remueve `package_link` del dron via `gz service /world/vlm_arena/remove`
3. **Misiones sin paquete**: Para misiones individuales 2/3/4, `package_link` se remueve automáticamente al inicio

El modelo del paquete está en `uav_simulator/models/delivery_package/` (separado de `package_cube` que pertenece a Petrobras).

Parámetros SITL relevantes (`mission_params_sitl.yaml`):

```yaml
gripper_enabled: true           # Activa el flujo de release
delivery_hover_release: true    # Hover a 0.5m (no aterriza)
```

## Opciones de Mecanismo

### Opción A: Release Pin con Servo (Recomendada para VLM)

La más ligera y simple. Un pin retenido por el servo sostiene una cuerda/hilo del que cuelga el paquete. Al rotar el servo, el pin se retira y el paquete cae.

```
        ┌──────────────┐
        │    DRONE     │
        │  (frame X500)│
        └──────┬───────┘
               │ montaje con zip-ties o soporte 3D
        ┌──────┴───────┐
        │   SG90 Servo │ ← 3 cables al FMU PWM
        │  ┌─────┐     │
        │  │ PIN ├──┐  │   PIN = alambre rígido o varilla 2mm
        │  └─────┘  │  │   El servo rota el PIN para liberar
        └───────────┼──┘
                    │ hilo nylon / cuerda fina
                    │
               ┌────┴────┐
               │ PAQUETE │  (~50-100g max para SG90)
               │ (First  │
               │  Aid Kit)│
               └─────────┘
```

**Materiales:**

| Componente | Especificación | Costo aprox. |
|------------|---------------|:------------:|
| Servo SG90 | 4.8-6V, 1.8kg/cm torque, 9g peso | ~$2-3 USD |
| Alambre rígido 2mm | Acero o latón, ~5cm largo (el "pin") | ~$0.50 |
| Hilo nylon | 0.5-1mm diámetro, ~30cm largo | ~$0.50 |
| Zip-ties | Para fijar servo al frame | ~$0.50 |
| Soporte impreso 3D (opcional) | PLA/PETG, ~5g | ~$1 |

**Diseño del soporte (impresión 3D):**

```
Vista lateral del soporte:
                    ┌─── agujero pasante para el pin
     ┌──────────────┤
     │  SOPORTE     │◄── se atornilla al frame o zip-tie
     │  (PLA)       │
     │   ┌──────┐   │
     │   │ SERVO│   │◄── cavity para alojar el servo
     │   │ SG90 │   │
     │   └──┬───┘   │
     └──────┼───────┘
            │ eje del servo
            │
    ┌───────┴───────┐
    │  HORN (brazo) │◄── horn estándar del SG90
    │    ┌──┐       │
    │    │PIN       │◄── pin insertado en el horn
    │    └──┘       │
    └───────────────┘

Vista superior:
    ┌────────────────────┐
    │     SOPORTE        │
    │  ┌──────────┐      │
    │  │  SERVO   │      │
    │  │   ◉ eje  │      │
    │  └──────────┘      │
    │      │             │
    │   ───┤PIN├── → hilo│──── al paquete
    │      │     guía    │
    └────────────────────┘
```

**Funcionamiento:**
1. **Cerrado** (PWM = 1000us / value 0.0): El horn del servo mantiene el pin atravesado por un ojal del hilo. El paquete queda retenido.
2. **Abierto** (PWM = 2000us / value 1.0): El servo rota 90°, el pin se retira del ojal, el hilo se suelta, el paquete cae por gravedad.

### Opción B: Gripper de Pinza con Servo

Más complejo pero reutilizable (puede agarrar y soltar múltiples veces).

```
        ┌──────────────┐
        │    DRONE     │
        └──────┬───────┘
               │
        ┌──────┴───────┐
        │   SG90 Servo │
        │    ◉ eje     │
        └──────┬───────┘
               │
        ┌──────┴───────┐
        │  PINZA 3D    │
        │  ╱        ╲  │  ← dos dedos articulados
        │ ╱  PAQUETE  ╲│    accionados por el servo
        │╱              │
        └──────────────┘
```

### Opción C: Electroimán

Sin partes móviles, pero requiere placa metálica en el paquete.

```
        ┌──────────────┐
        │    DRONE     │
        └──────┬───────┘
               │
        ┌──────┴───────┐
        │ ELECTROIMÁN  │ ← alimentado vía MOSFET + AUX PWM
        │   (5V, 3kg)  │
        └──────┬───────┘
               │ fuerza magnética
        ┌──────┴───────┐
        │ PLACA METAL  │ ← adherida al paquete
        │  + PAQUETE   │
        └──────────────┘
```

## Cableado a Pixhawk 6X

La Pixhawk 6X tiene dos grupos de salidas PWM:

```
╔══════════════════════════════════════════════════════════════╗
║                      PIXHAWK 6X                              ║
║                                                              ║
║  FMU PWM OUT (conector superior, 8 pines)                    ║
║  ┌───┬───┬───┬───┬───┬───┬───┬───┐                          ║
║  │ 1 │ 2 │ 3 │ 4 │ 5 │ 6 │ 7 │ 8 │                          ║
║  └─┬─┴─┬─┴─┬─┴─┬─┴─┬─┴───┴───┴───┘                          ║
║    │   │   │   │   │                                          ║
║    M1  M2  M3  M4  SERVO ◄── usar canal 5 (o 6/7/8)          ║
║                    gripper                                    ║
║                                                              ║
║  Pinout de cada canal:                                       ║
║  ┌─────────────────┐                                         ║
║  │ S │ + │ - │     │  S = Signal (PWM)                       ║
║  │   │5V │GND│     │  + = Voltaje (5V del rail)              ║
║  └───┴───┴───┘     │  - = Ground                             ║
║                    ║                                          ║
╚══════════════════════════════════════════════════════════════╝
```

**Conexión del servo SG90:**

```
Servo SG90 (3 cables)         Pixhawk 6X FMU PWM
┌────────────────┐            ┌────────────────┐
│ Naranja (Signal)───────────── S (canal 5)    │
│ Rojo    (VCC)  ───────────── + (5V rail)     │
│ Marrón  (GND)  ───────────── - (GND)        │
└────────────────┘            └────────────────┘
```

> **Nota**: El SG90 consume ~250mA bajo carga. El rail de 5V de la Pixhawk 6X puede alimentarlo directamente. Si usas un servo más grande (MG996R, ~1.5A) o un electroimán, necesitas un **BEC externo de 5V** conectado al rail.

## Configuración en QGroundControl

### Paso 1: Asignar función al canal

1. Conectar Pixhawk a QGroundControl
2. Ir a **Vehicle Setup > Actuators**
3. En la sección **Actuator Outputs > FMU**:
   - Buscar el canal usado (ej. **FMU CH5**)
   - Asignar la función: **Gripper** (PX4 v1.14+) o **RC AUX 1**
4. Configurar rangos PWM:

```
┌──────────────────────────────────────────────────┐
│ QGroundControl > Vehicle Setup > Actuators       │
│                                                  │
│ FMU MAIN outputs                                 │
│ ┌────────┬───────────┬──────────────────────────┐│
│ │ Channel│ Function  │ PWM Range                ││
│ ├────────┼───────────┼──────────────────────────┤│
│ │ CH 1   │ Motor 1   │ 1000 ─────────── 2000   ││
│ │ CH 2   │ Motor 2   │ 1000 ─────────── 2000   ││
│ │ CH 3   │ Motor 3   │ 1000 ─────────── 2000   ││
│ │ CH 4   │ Motor 4   │ 1000 ─────────── 2000   ││
│ │ CH 5   │ Gripper   │ 1000 ─── 1500 ── 2000   ││◄── ESTE
│ │        │           │ (closed) (mid) (open)    ││
│ └────────┴───────────┴──────────────────────────┘│
│                                                  │
│ Disarmed value: 1000  (servo cerrado al desarmar)│
│ Min:           1000  (cerrado = agarrando)       │
│ Max:           2000  (abierto = soltar)           │
└──────────────────────────────────────────────────┘
```

### Paso 2: Parámetros PX4 relevantes

Verificar/ajustar en QGroundControl > **Parameters**:

| Parámetro | Valor | Descripción |
|-----------|-------|-------------|
| `PWM_FMU_FUNC5` | Gripper (o RC AUX1) | Función asignada al canal 5 |
| `PWM_FMU_DIS5` | 1000 | PWM cuando desarmado |
| `PWM_FMU_MIN5` | 1000 | PWM mínimo (cerrado) |
| `PWM_FMU_MAX5` | 2000 | PWM máximo (abierto) |

Si usas la función nativa Gripper de PX4 (v1.14+):

| Parámetro | Valor | Descripción |
|-----------|-------|-------------|
| `PD_GRIPPER_EN` | 1 | Habilitar subsistema gripper |
| `PD_GRIPPER_TYPE` | 0 | Tipo servo (0=Servo, 1=no usado) |
| `PD_GRIPPER_TIMEOUT` | 3.0 | Timeout de operación (s) |

## Mapeo Software - Hardware

```
mission_params_real.yaml          PX4 / Pixhawk 6X            Hardware
┌─────────────────────┐     ┌─────────────────────┐     ┌──────────────┐
│ gripper_enabled: true│     │                     │     │              │
│                     │     │ MAV_CMD_DO_SET_      │     │   SG90       │
│ gripper_actuator_   │────►│ ACTUATOR (cmd 187)   │────►│   SERVO      │
│ index: 1            │     │                     │     │              │
│                     │     │ param1 = value       │     │ PWM 1000-2000│
│ gripper_open_value: │     │ (normalizado 0-1     │     │ us           │
│ 1.0                 │     │  → PX4 mapea a       │     │              │
│                     │     │  PWM_FMU_MIN/MAX)    │     │ 0° ──── 90°  │
│ gripper_close_value:│     │                     │     │ (cerrado/abie│
│ 0.0                 │     │                     │     │  rto)        │
└─────────────────────┘     └─────────────────────┘     └──────────────┘

Flujo de la señal:
  mission_manager_node.py
        │
        │ CommandLong.Request(command=187, param1=1.0)
        ▼
  MAVROS (/mavros/cmd/command)
        │
        │ MAVLink: MAV_CMD_DO_SET_ACTUATOR
        ▼
  PX4 Firmware (Pixhawk 6X)
        │
        │ Actuator output → FMU CH5
        ▼
  PWM Signal (1000-2000 us)
        │
        │ Cable naranja (signal)
        ▼
  Servo SG90 → rota horn → libera pin → paquete cae
```

## Pruebas Paso a Paso

### 1. Probar servo manualmente (sin dron, sin misión)

Conectar servo a Pixhawk, armar vía QGC, y probar con `mavros`:

```bash
# Terminal 1: Lanzar MAVROS
ros2 launch mavros px4.launch fcu_url:=/dev/ttyACM0:921600

# Terminal 2: Probar abrir gripper (actuador 1 = 1.0)
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong \
  "{command: 187, param1: 1.0, param2: .NaN, param3: .NaN, param4: .NaN, param5: .NaN, param6: .NaN, param7: 0.0}"

# Probar cerrar gripper (actuador 1 = 0.0)
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong \
  "{command: 187, param1: 0.0, param2: .NaN, param3: .NaN, param4: .NaN, param5: .NaN, param6: .NaN, param7: 0.0}"
```

> **Seguridad**: Si el servo no responde, verificar que el canal 5 tiene la función Gripper/AUX asignada en QGC y que el vehículo está armado.

### 2. Probar con misión HITL (sin hélices)

```bash
# Quitar TODAS las hélices
# SYS_HITL=1 en QGC

# Terminal 1: Gazebo
ros2 launch uav_simulator vlm_sim.launch.py world_mode:=arena

# Terminal 2: Misión HITL (gripper_enabled: true en hitl.yaml)
ros2 launch vlm_mission vlm_mission_hitl.launch.py

# Terminal 3: Iniciar misión 1 (delivery)
ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"

# Observar: al aterrizar en T1, el servo debe abrir y cerrar
# Monitorear estado:
ros2 topic echo /vlm/gripper_state
ros2 topic echo /vlm/mission_status
```

### 3. Probar en dron real (con hélices, vuelo real)

```bash
# Verificar:
# ✓ Servo conectado y probado (paso 1)
# ✓ Paquete enganchado al mecanismo
# ✓ Batería cargada
# ✓ Área despejada

ros2 launch vlm_mission vlm_mission_real.launch.py
ros2 topic pub --once /vlm/mission_1_start std_msgs/msg/Bool "{data: true}"
```

## Ajuste de Tiempos

Si el servo es más lento o el mecanismo necesita más tiempo:

```yaml
# mission_params_real.yaml
mission_manager:
  ros__parameters:
    gripper_open_wait_seconds: 3.0   # más tiempo para que el servo abra
    gripper_confirm_seconds: 2.0     # más tiempo de confirmación
```

Si el servo tiene un ángulo diferente o la dirección está invertida:

```yaml
    gripper_open_value: 0.0    # invertir: 0.0 = abierto
    gripper_close_value: 1.0   # invertir: 1.0 = cerrado
```

Si usas un canal diferente (ej. FMU CH6):

```yaml
    gripper_actuator_index: 2  # param2 en MAV_CMD_DO_SET_ACTUATOR
```

> El `gripper_actuator_index` mapea a `param1`-`param6` del comando MAVLink: index 1 = param1 (actuator 1), index 2 = param2 (actuator 2), etc.

## Troubleshooting

| Problema | Causa probable | Solución |
|----------|---------------|----------|
| Servo no se mueve | Canal sin función asignada | Asignar Gripper/AUX en QGC Actuators |
| Servo vibra pero no rota | Voltaje insuficiente | Agregar BEC 5V externo al rail PWM |
| Servo se mueve al armar | `PWM_FMU_DIS5` incorrecto | Setear `PWM_FMU_DIS5=1000` (posición cerrada) |
| Paquete no se suelta | Pin atascado / hilo enredado | Verificar mecánica, lubricar pin, hilo más fino |
| `CommandLong service not ready` | MAVROS no conectado | Verificar `fcu_url` y conexión USB/serial |
| Servo responde en QGC pero no desde ROS | Vehículo no armado | PX4 requiere estar armado para actuadores |
| `gripper_state` no se publica | `gripper_enabled: false` | Cambiar a `true` en el YAML correspondiente |
