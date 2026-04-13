# VLM Air Arena - Navigation Map

## Arena Layout

```
                    NORTH (Y+)
                       |
     NW ━━━━━━━━━━━━━ N ━━━━━━━━━━━━━ NE
     │  [Tower/T2]    │               │ [Delivery/T1]
     │                │               │
     │     ┌─────┐    │               │     ╋
     │     │     │    │    [Gate]     │   (Red Cross)
     │     └─────┘    │               │
     │                │               │
WEST ┼────────────────┼───────────────┼──── EAST (X+)
     │                │               │
     │                │               │
     │                │    [Gate]     │
     │                │               │     ┌───┐
     │                │               │     │   │ [Building/T3]
     │                │               │     └───┘
     │                │               │
     SW ━━━━━━━━━━━━━ S ━━━━━━━━━━━━━ SE
     │ [H] Start/T4   │               │
                      |
                   SOUTH (Y-)
```

## Target Positions

| Target | Position | Name | Coordinates |
|--------|----------|------|-------------|
| T1 | NE | Delivery (Red Cross) | (6, 6) |
| T2 | NW | Electrical Tower | (-6, 6) |
| T3 | SE | Tall Building | (6, -6) |
| T4 | SW | Landing Pad (Start) | (-6, -6) |

## QR Code Data at Each Crossroad

| Crossroad | World Position | QR Data | Description |
|-----------|----------------|---------|-------------|
| SW | (-6, -6) | `E,N,E,S,4` | At Target 4 (Start) |
| S | (0, -6) | `E,W,E,W,0` | South mid |
| SE | (6, -6) | `N,W,N,W,3` | At Target 3 (Building) |
| W | (-6, 0) | `E,N,E,S,0` | West mid |
| C | (0, 0) | `E,W,E,W,0` | Center |
| E | (6, 0) | `N,W,S,W,0` | East mid |
| NW | (-6, 6) | `E,E,S,S,2` | At Target 2 (Tower) |
| N | (0, 6) | `E,W,E,W,0` | North mid |
| NE | (6, 6) | `S,W,S,W,1` | At Target 1 (Delivery) |

## QR Data Format

```
DIR_T1,DIR_T2,DIR_T3,DIR_T4,TARGET
```

- **DIR_T1**: Direction (N/E/S/W) to reach Target 1
- **DIR_T2**: Direction to reach Target 2
- **DIR_T3**: Direction to reach Target 3
- **DIR_T4**: Direction to reach Target 4
- **TARGET**: Current target (0 = not a target, 1-4 = at that target)

## Example Navigation

**Mission: Go from Start (SW) to Delivery (NE)**

1. Start at SW, read QR: `E,N,E,S,4`
   - First char 'E' = go East to reach T1
   
2. At S, read QR: `E,W,E,W,0`
   - First char 'E' = continue East
   
3. At SE, read QR: `N,W,N,W,3`
   - First char 'N' = go North
   
4. At E, read QR: `N,W,S,W,0`
   - First char 'N' = go North
   
5. At NE, read QR: `S,W,S,W,1`
   - Last char '1' = Arrived at Target 1!

## Debug / Visualization

To view the vision debug image (line, markers, QR overlay) published by `vision_detector_node` on `/vlm/vision/debug_image`:

```bash
ros2 run rqt_image_view rqt_image_view
```

In the GUI, select the topic `/vlm/vision/debug_image`.
