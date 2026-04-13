# Arena VLM - Layout y Modelos

## Mapa de la Arena

El mundo `vlm_arena.sdf` tiene una cuadrícula de calles con QRs de navegación en cada intersección:

```
                                              T1(6,10.5)
                                              Delivery marker
                                                  |
         NW(-6,6)---N(0,6)---NE(6,6)         T2(9,6)
          |          |          |              Tower
         W(-6,0)---C(0,0)---E(6,0)
          |          |          |
H(-10.5,-6)--SW(-6,-6)--S(0,-6)--SE(6,-6)
Landing pad                         Building T3(6,-6)
```

## Targets

| Target | Posición | Modelo | Misión |
|--------|----------|--------|--------|
| T1 | (6, 10.5) | `delivery_marker` (cruz roja) | First Aid Kit delivery + landing |
| T2 | (9, 6) | `electrical_tower` (pilón eléctrico) | Orbit inspection de aisladores |
| T3 | (6, -6) | `tall_building` | Orbit scan de víctimas |
| T4 | (-10.5, -6) | `landing_pad` (H azul/blanca) | Return home + landing final |

## QR Codes de Navegación

QR codes en el suelo (0.3x0.3m) en cada intersección. Material PBR con roughness=1.0, metalness=0.0 para máxima legibilidad.

Formato de datos: `DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET`

Para regenerar los QR codes:
```bash
cd ros2_ws/src/uav_simulator
python3 scripts/generate_qr_codes.py
```

## Modelos Custom

- **electrical_tower**: Pilón eléctrico tipo torre de transmisión (4 patas, travesaños, aisladores). Incluye QR codes en los aisladores para Mission 2.
- **tall_building**: Edificio de 3m de altura. QR codes de víctimas en las caras laterales para Mission 3.
- **delivery_marker**: Cruz roja en el suelo (1x1m) para centrado visual de entrega.
- **landing_pad**: Pad con letra H blanca sobre fondo azul para landing final.
- **x500_vlm**: Drone X500 con cámara downward (640x480), cámara forward (640x480) y link visual del paquete de delivery (`package_link`). El `package_link` se remueve dinámicamente para misiones 2/3/4 individuales.
- **delivery_package**: Paquete de primeros auxilios (8×8×3cm, 80g) con gancho de alambre y etiqueta de cruz roja. Modelo independiente usado para spawn dinámico al soltar el paquete en Misión 1. Directorio: `models/delivery_package/`.
- **package_cube**: Cubo negro 10cm con QR, usado exclusivamente por la simulación Petrobras (Phase 4). No confundir con `delivery_package`.
- **street_section**: Secciones de calle con línea punteada central negra para line following.
- **gate_obstacle**: Gates roja y amarilla para obstacle avoidance.

## Scripts de Arena

| Script | Descripción |
|--------|-------------|
| `scripts/remove_target_qrs.sh` | Elimina los QR targets (`qr_t1`..`qr_t4`) de la simulación en ejecución para probar el escenario de competencia real |

## Mundos Disponibles

| Modo | World SDF | Spawn position | Descripción |
|------|-----------|----------------|-------------|
| `arena` | `vlm_arena.sdf` | (-10.5, -6, 0.05) | Arena principal VLM con cuadrícula de calles, QRs de navegación y targets |
| `challenge` | `vlm_challenge.sdf` | (-3, 0, 1.0) | Modo con obstáculos móviles |
| `moving` | `vlm_moving_landing.sdf` | (-3, 0, 1.0) | Landing pad en movimiento |

## PETROBRAS Arena

Arena de 8m × 8m con centro en el origen (esquinas ±4m), red de protección a 4m de altura.

```
  Y=4 ┌──────────────────────────────────────┐
      │  GB1(-1.5,3)      GB3(3,3)          │
      │            GB2(0,2)     ╱            │
      │ SP1(-2,1)  ╱           ╱             │
      │    [pier]╱            ╱              │
      │         ╱  Pipeline  ╱               │
      │        ╱   (10m)    ╱                │
      │       ╱            ╱    SP2(2,-3)    │
      │ CB(-3,-3.25)      ╱    [pier]        │
  Y=-4└──────────────────────────────────────┘
     X=-4                                   X=4
```

### Elementos y Posiciones

| Elemento | Centro (X, Y) | Dimensiones | Z (elevación) |
|----------|---------------|-------------|----------------|
| Base Costeira (CB) | (-3.0, -3.25) | 2.0m × 1.5m | 0.5m |
| Suspended Platform 1 (SP1) | (-2.0, 1.0) | 1.0m pad + 0.5m pier | 1.25m |
| Suspended Platform 2 (SP2) | (2.0, -3.0) | 1.0m pad + 0.5m pier | 1.25m |
| Ground Base 1 (GB1) | (-1.5, 3.0) | 1.0m × 1.0m | suelo |
| Ground Base 2 (GB2) | (0.0, 2.0) | 1.0m × 1.0m | suelo |
| Ground Base 3 (GB3) | (3.0, 3.0) | 1.0m × 1.0m | suelo |
| Pipeline | (-0.7,-4.7) → (2.7,4.7) | Ø300mm, 10m, 70° | ~0.3m |

### Dimensiones de Bases (Figura 4)

**Base Costeira** (2m × 1.5m):
- Rectángulo azul exterior: 2.0m × 1.5m
- Cuadrado amarillo interior: 1.5m × 1.0m (margen 0.25m por lado)
- Círculo azul: Ø0.8m (centrado)
- Cruz amarilla: 0.5m (centrada)

**Bases Terrestres y Suspensas** (1m × 1m):
- Cuadrado azul: 1.0m × 1.0m
- Franjas amarillas perimetrales: 5cm de ancho
- Anillo amarillo: Ø0.8m exterior
- Centro azul: Ø0.5m interior
- Cruz amarilla dentro del centro

**Plataformas Suspensas** — estructura pier + pad:
- Pad de aterrizaje: 1.0m × 1.0m (con target)
- Pier de soporte: 0.5m × 1.0m (conecta el pad a la pared)
- SP1: pier hacia pared izquierda, separación 1m de la pared
- SP2: pier hacia pared derecha, separación 1m de la pared, 0.5m del borde inferior

### Modelos Petrobras

| Modelo | Directorio | Descripción |
|--------|-----------|-------------|
| `coastal_base` | `models/coastal_base/` | Base costeira 2m×1.5m, elevada 0.5m, target de aterrizaje |
| `ground_base` | `models/ground_base/` | Base terrestre 1m×1m, al nivel del suelo |
| `suspended_platform` | `models/suspended_platform/` | Plataforma elevada 1.25m con pier, rotable 180° |
| `orange_pipeline` | `models/orange_pipeline/` | Oleoduto PVC Ø300mm, 10m, diagonal con soportes |
| `gas_display` | `models/gas_display/` | Display digital 11cm×11cm para lectura de gas |
| `package_cube` | `models/package_cube/` | Cubo negro 10cm con QR de destino |

### Mundos

| Fase | World SDF | Contenido adicional |
|------|-----------|---------------------|
| Phase 1 | `petrobras_arena.sdf` | Arena base (sin extras) |
| Phase 2 | `petrobras_phase2.sdf` | Arena + sensores en oleoduto |
| Phase 3 | `petrobras_phase3.sdf` | Arena + displays en bases SP1, SP2, GB2 |
| Phase 4 | `petrobras_phase4.sdf` | Arena + paquetes en bases GB1, GB3, SP1 |
