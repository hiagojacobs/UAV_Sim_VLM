import os
import re
import argparse
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

def plot_model(model_name, paths, mission_dir, mission_id, target_data):
    plt.figure(figsize=(12, 10))
    plt.style.use('ggplot')
    
    # Mapeo de colores consistentes (User request)
    color_map = {
        'llama3.2-vision_11b': '#1f77b4', # Llama3_2 (Azul)
        'llava-llama3': '#ff7f0e',        # Llama3 (Naranja)
        'moondream': '#2ca02c',           # Moondream (Verde)
        'no_vlm': '#d62728'               # no_vlm (Roja)
    }
    
    # Buscar coincidencia parcial para los nombres
    color = '#1f77b4' # Azul por defecto
    for key, val in color_map.items():
        if key in model_name:
            color = val
            break
    
    all_x, all_y = [], []
    print(f"  -> Generando gráfica para {model_name}...")
    
    for trial_path in paths:
        try:
            df = pd.read_csv(os.path.join(trial_path, "path_2d.csv"))
            if df.empty: continue
            
            x, y = df['x_north'].to_numpy(), df['y_east'].to_numpy()
            
            # Limpieza de salto inicial
            dist_sq = np.diff(x)**2 + np.diff(y)**2
            jumps = np.where(dist_sq > 25.0)[0]
            if len(jumps) > 0:
                x, y = x[jumps[-1] + 1:], y[jumps[-1] + 1:]
            
            if len(x) < 10: continue

            # Resampleo para promediar
            interp_idx = np.linspace(0, 1, 1000)
            curr_idx = np.linspace(0, 1, len(x))
            all_x.append(np.interp(interp_idx, curr_idx, x))
            all_y.append(np.interp(interp_idx, curr_idx, y))
        except: continue

    if not all_x:
        print(f"  [!] No hay datos suficientes para {model_name}")
        return

    mean_x, mean_y = np.mean(all_x, axis=0), np.mean(all_y, axis=0)
    std_x, std_y = np.std(all_x, axis=0), np.std(all_y, axis=0)
    
    # 1. Trayectoria Promedio (Sin sombreado de desviación)
    plt.plot(mean_y, mean_x, color=color, linewidth=3, label=f"{model_name} Average (Degraded)")
    
    # 2. RUTA PERFECTA (no_vlm_trial1)
    perfect_path = os.path.join(mission_dir, "no_vlm_trial1", "path_2d.csv")
    if os.path.exists(perfect_path):
        try:
            df_p = pd.read_csv(perfect_path)
            xp, yp = df_p['x_north'].to_numpy(), df_p['y_east'].to_numpy()
            dist_sq = np.diff(xp)**2 + np.diff(yp)**2
            jumps = np.where(dist_sq > 25.0)[0]
            if len(jumps) > 0: xp, yp = xp[jumps[-1] + 1:], yp[jumps[-1] + 1:]
            
            plt.plot(yp, xp, 'k:', linewidth=3, alpha=0.8, label="Ideal Path (Normal Environment)")
        except: pass

    # 3. Target Matemático (muy suave de fondo)
    if target_data['x'] is not None:
        plt.plot(target_data['y'], target_data['x'], 'k--', alpha=0.1, label="Mathematical Target")
        pad = 6.0
        plt.xlim(np.min(target_data['y']) - pad, np.max(target_data['y']) + pad)
        plt.ylim(np.min(target_data['x']) - pad, np.max(target_data['x']) + pad)

    plt.title(f"Trajectory Analysis: {model_name} (Degraded)\nMission {mission_id}", fontsize=16)
    plt.xlabel("East (m)"); plt.ylabel("North (m)")
    plt.legend(loc='upper right', frameon=True)
    plt.axis('equal'); plt.grid(True, linestyle='--', alpha=0.5)
    
    # Guardar archivo individual en PDF (Vectorizado para papers)
    safe_name = model_name.replace('.', '_')
    output_path = os.path.join(mission_dir, f"individual_avg_{safe_name}_m{mission_id}.pdf")
    plt.savefig(output_path, bbox_inches='tight')
    plt.close()
    print(f"  ✅ Guardada: {output_path}")

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mission', type=str, default="1")
    args = parser.parse_args()

    mission_dir = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission{args.mission}'
    if not os.path.exists(mission_dir): return

    model_groups = {}
    pattern = re.compile(r'^(.+)_degraded_trial(\d+)$')
    
    target_data = {'x': None, 'y': None}

    # Identificar modelos y extraer target
    for d in sorted(os.listdir(mission_dir)):
        path = os.path.join(mission_dir, d)
        if not os.path.isdir(path): continue
        m = pattern.match(d)
        if m:
            model_name = m.group(1)
            csv_path = os.path.join(path, "path_2d.csv")
            if os.path.exists(csv_path):
                model_groups.setdefault(model_name, []).append(path)
                if target_data['x'] is None:
                    df = pd.read_csv(csv_path)
                    if 'x_target' in df.columns:
                        target_data['x'] = df['x_target'].dropna().to_numpy()
                        target_data['y'] = df['y_target'].dropna().to_numpy()

    print(f"🔍 Generando gráficas individuales para Misión {args.mission}...")
    for model_name, paths in model_groups.items():
        plot_model(model_name, paths, mission_dir, args.mission, target_data)

if __name__ == "__main__":
    main()
