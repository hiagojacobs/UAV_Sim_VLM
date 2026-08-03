import os
import re
import argparse
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import PathPatch
from matplotlib.path import Path

def main():
    parser = argparse.ArgumentParser(description="Genera gráficas de trayectoria promedio con desviación estándar.")
    parser.add_argument('--mission', type=str, default="1", help="ID de la misión (ej: 1, 2)")
    parser.add_argument('--output', type=str, help="Nombre del archivo de salida")
    args = parser.parse_args()

    mission_dir = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission{args.mission}'

    if not os.path.exists(mission_dir):
        print(f"Error: No se encontró la carpeta {mission_dir}")
        return

    # 1. Agrupar carpetas por modelo (solo DEGRADED)
    model_groups = {}
    # Buscamos específicamente el patrón con _degraded_
    pattern = re.compile(r'^(.+)_degraded_trial(\d+)$')
    
    # También incluimos no_vlm_degraded si existe
    for d in sorted(os.listdir(mission_dir)):
        path = os.path.join(mission_dir, d)
        if not os.path.isdir(path):
            continue
        
        m = pattern.match(d)
        if m:
            model_name = m.group(1)
            csv_path = os.path.join(path, "path_2d.csv")
            if os.path.exists(csv_path):
                model_groups.setdefault(model_name, []).append(path)

    if not model_groups:
        print(f"No se encontraron datos DEGRADED válidos en mission{args.mission}")
        return

    plt.style.use('ggplot')
    colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b', '#e377c2']
    
    plt.figure(figsize=(14, 12))
    
    # Intentar cargar la trayectoria objetivo (target) de cualquier trial
    target_x = None
    target_y = None

    for model_idx, (model_name, paths) in enumerate(model_groups.items()):
        color = colors[model_idx % len(colors)]
        if 'no_vlm' in model_name:
            color = 'black'
        
        all_x = []
        all_y = []
        
        print(f"Procesando modelo (DEGRADED): {model_name} ({len(paths)} trials)")
        
        for trial_path in paths:
            csv_file = os.path.join(trial_path, "path_2d.csv")
            try:
                df = pd.read_csv(csv_file)
                if df.empty: continue
                
                x = df['x_north'].to_numpy()
                y = df['y_east'].to_numpy()
                
                # Guardar target si no lo tenemos (es el mismo para la misión)
                if target_x is None and 'x_target' in df.columns and not df['x_target'].isna().all():
                    target_x = df['x_target'].dropna().to_numpy()
                    target_y = df['y_target'].dropna().to_numpy()

                # Limpiar salto inicial del EKF
                diff_x = np.diff(x)
                diff_y = np.diff(y)
                dist_sq = diff_x**2 + diff_y**2
                jumps = np.where(dist_sq > 25.0)[0]
                if len(jumps) > 0:
                    x = x[jumps[-1] + 1:]
                    y = y[jumps[-1] + 1:]
                
                if len(x) < 10: continue

                # Resamplear a 1000 puntos para promediar
                # Usamos el índice normalizado como base para la interpolación espacial
                interp_idx = np.linspace(0, 1, 1000)
                curr_idx = np.linspace(0, 1, len(x))
                
                x_resampled = np.interp(interp_idx, curr_idx, x)
                y_resampled = np.interp(interp_idx, curr_idx, y)
                
                all_x.append(x_resampled)
                all_y.append(y_resampled)
                
            except Exception as e:
                print(f"  Error en trial {trial_path}: {e}")

        if not all_x: continue
        
        all_x = np.array(all_x)
        all_y = np.array(all_y)
        
        mean_x = np.mean(all_x, axis=0)
        mean_y = np.mean(all_y, axis=0)
        std_x = np.std(all_x, axis=0)
        std_y = np.std(all_y, axis=0)
        
        # Trayectoria promedio
        plt.plot(mean_y, mean_x, color=color, linewidth=2.5, label=f"{model_name} (avg)")
        
        # Desviación estándar (Sombreado tipo "tubo" o "envolvente")
        # Calculamos la desviación total (magnitud) para un sombreado más ceñido a la ruta
        std_magnitude = np.sqrt(std_x**2 + std_y**2)
        
        plt.fill_between(mean_y, mean_x - std_x, mean_x + std_x, color=color, alpha=0.2, label='_nolegend_')
        plt.fill_betweenx(mean_x, mean_y - std_y, mean_y + std_y, color=color, alpha=0.2, label='_nolegend_')

    # Graficar Target Path (referencia matemática)
    if target_x is not None and len(target_x) > 0:
        plt.plot(target_y, target_x, 'k--', alpha=0.3, linewidth=1, label="Mathematical Target")

    # 2. AGREGAR RUTA "PERFECTA" (no_vlm_trial1)
    perfect_path = os.path.join(mission_dir, "no_vlm_trial1", "path_2d.csv")
    if os.path.exists(perfect_path):
        try:
            df_p = pd.read_csv(perfect_path)
            xp = df_p['x_north'].to_numpy()
            yp = df_p['y_east'].to_numpy()
            
            # Limpiar salto inicial
            dist_sq = np.diff(xp)**2 + np.diff(yp)**2
            jumps = np.where(dist_sq > 25.0)[0]
            if len(jumps) > 0:
                xp = xp[jumps[-1] + 1:]
                yp = yp[jumps[-1] + 1:]
            
            plt.plot(yp, xp, color='green', linestyle=':', linewidth=3, alpha=0.9, label="Ideal Reference (No VLM)")
            print(f"✅ Añadida ruta perfecta: no_vlm_trial1")
        except Exception as e:
            print(f"⚠️ No se pudo cargar la ruta perfecta: {e}")
    else:
        print(f"ℹ️ No se encontró no_vlm_trial1 para usar como referencia perfecta.")

    # Ajustar Zoom automáticamente basándose en los datos
    # Encontramos los límites de todas las trayectorias procesadas
    all_processed_x = []
    all_processed_y = []
    for model_name, paths in model_groups.items():
        # Re-usamos una lógica simple para obtener límites sin procesar todo de nuevo
        # O simplemente usamos los límites del target si existe
        pass

    if target_x is not None:
        pad = 5.0 # metros de margen
        plt.xlim(np.min(target_y) - pad, np.max(target_y) + pad)
        plt.ylim(np.min(target_x) - pad, np.max(target_x) + pad)

    plt.title(f"Average Trajectory with Standard Deviation (DEGRADED) - Mission {args.mission}", fontsize=16)
    plt.xlabel("East (m)", fontsize=12)
    plt.ylabel("North (m)", fontsize=12)
    plt.legend(loc='upper right', fontsize='small', ncol=1, frameon=True)
    plt.grid(True, linestyle='--', alpha=0.7)
    plt.axis('equal')
    
    output_name = args.output if args.output else f"avg_trajectory_degraded_std_m{args.mission}.png"
    output_path = os.path.join(mission_dir, output_name)
    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    print(f"\n✅ Gráfica guardada en: {output_path}")

if __name__ == "__main__":
    main()
