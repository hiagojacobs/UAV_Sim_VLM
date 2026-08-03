#!/usr/bin/env python3
import os
import shutil

src_dir = os.path.expanduser('~/UAV_Sim_VLM/ros2_ws/src/uav_simulator/models/qr_marker/textures')
backup_dir = os.path.join(src_dir, 'backup_clear')

print("Restaurando QRs limpios...")
if not os.path.exists(backup_dir):
    print("No hay backup de QRs limpios. No se puede restaurar.")
    exit(1)

restored_count = 0
for fname in os.listdir(backup_dir):
    if fname.endswith('.png'):
        backup_path = os.path.join(backup_dir, fname)
        filepath = os.path.join(src_dir, fname)
        
        shutil.copy(backup_path, filepath)
        print(f"  [+] {fname} restaurado.")
        restored_count += 1

print(f"¡Listo! Se restauraron {restored_count} texturas de QR a su estado perfecto en Gazebo.")

