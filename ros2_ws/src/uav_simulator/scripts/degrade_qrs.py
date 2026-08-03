#!/usr/bin/env python3
import numpy as np
from PIL import Image, ImageFilter, ImageDraw, ImageFont
import os
import shutil

src_dir = os.path.expanduser('~/UAV_Sim_VLM/ros2_ws/src/uav_simulator/models/qr_marker/textures')
backup_dir = os.path.join(src_dir, 'backup_clear')
os.makedirs(backup_dir, exist_ok=True)

qr_text_map = {
    'qr_c.png': 'N,E,S,W,0', 'qr_e.png': 'N,N,S,W,0', 'qr_n.png': 'E,E,S,W,0',
    'qr_s.png': 'N,N,E,W,0', 'qr_w.png': 'E,N,E,W,0', 'qr_ne.png': 'N,E,S,W,0',
    'qr_nw.png': 'E,E,S,S,0', 'qr_se.png': 'N,N,E,W,0', 'qr_sw.png': 'E,N,E,W,0',
    'qr_t1.png': 'N,S,S,S,1', 'qr_t2.png': 'W,W,W,W,2', 'qr_t3.png': 'W,W,W,W,3',
    'qr_t4.png': 'E,E,E,E,4', 'qr_tower_a.png': 'INSUL_A', 'qr_tower_b.png': 'INSUL_B',
    'qr_tower_c.png': 'INSUL_C', 'qr_bldg_e.png': 'VICTIM:Child:Floor2',
    'qr_bldg_n.png': 'VICTIM:Adult:Floor1', 'qr_bldg_s.png': 'INFO:Emergency_Exit',
    'qr_bldg_w.png': 'VICTIM:Adult:Floor3'
}

print("Degradando QRs intermitentemente (1 sí, 1 no) para simular daño parcial...")
for i, (fname, text_val) in enumerate(qr_text_map.items()):
    filepath = os.path.join(src_dir, fname)
    backup_path = os.path.join(backup_dir, fname)
    
    if not os.path.exists(backup_path) and os.path.exists(filepath):
        shutil.copy(filepath, backup_path)
        
    if not os.path.exists(backup_path):
        continue
            
    if i % 2 != 0:
        shutil.copy(backup_path, filepath)
        print(f"  [+] {fname} se dejó NORMAL.")
        continue
        
    img = Image.open(backup_path).convert('L')
    arr = np.array(img, dtype=np.float32)
    noise = np.random.normal(0, 50, arr.shape)
    arr_noisy = np.clip(arr + noise, 0, 255).astype(np.uint8)
    
    img_deg = Image.fromarray(arr_noisy).convert('RGB')
    draw = ImageDraw.Draw(img_deg)
    w, h = img_deg.size
    
    # 1. Romper el patrón de búsqueda (Finder Pattern) Arriba a la Derecha.
    # Pyzbar requiere los 3 cuadrados grandes de las esquinas. Si borramos uno, 
    # garantizamos que el algoritmo clásico de visión falle al 100%.
    rect_size = w // 4
    draw.rectangle([w - rect_size, 0, w, rect_size], fill=(150, 150, 150))
    
    # 2. Agregar algunas "partes faltantes" (agujeros de desgaste/suciedad)
    for _ in range(4):
        cx = np.random.randint(0, w)
        cy = np.random.randint(0, h)
        r = np.random.randint(w//15, w//8)
        draw.ellipse([cx-r, cy-r, cx+r, cy+r], fill=(150, 150, 150))
        
    # 3. Etiqueta Textual de rescate. 
    # Las VLMs no pueden decodificar matrices binarias de QR internamente. 
    # Su capacidad "zero-shot" aquí depende de leer el texto humano de abajo.
    try: font = ImageFont.truetype("DejaVuSans-Bold.ttf", int(w/6))
    except IOError:
        try: font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(w/6))
        except IOError: font = ImageFont.load_default()
            
    try:
        bbox = draw.textbbox((0, 0), text_val, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    except AttributeError:
        tw, th = draw.textsize(text_val, font=font)
        
    # Dibujamos un fondo de contraste para que el texto sea nítido para la VLM
    draw.rectangle([ (w - tw)/2 - 5, h - th - 10, (w + tw)/2 + 5, h ], fill=(255, 255, 255))
    draw.text(((w - tw) / 2, h - th - 5), text_val, fill=(0, 0, 0), font=font)
    
    img_deg = img_deg.filter(ImageFilter.GaussianBlur(radius=0.5))
    img_deg.save(filepath)
    print(f"  [+] {fname} transformado en etiqueta textual (QR DESTRUIDO).")

print("¡Listo! Escenario degradado activado.")
