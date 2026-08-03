import os
import re
import argparse
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

def main():
    parser = argparse.ArgumentParser(description="Genera gráficas de trayectoria promedio (DEGRADED) con referencia no_vlm_trial1.")
    parser.add_argument('--mission', type=str, default="1", help="ID de la misión (ej: 1, 2)")
    args = parser.parse_args()

    mission_dir = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission{args.mission}'

    if not os.path.exists(mission_dir):
        print(f"Error: No se encontró la carpeta {mission_dir}")
        return

    # 1. Agrupar carpetas por modelo (solo DEGRADED)
    model_groups = {}
    pattern = re.compile(r'^(.+)_degraded_trial(\d+)$')
    
    for d in sorted(os.listdir(mission_dir)):
        path = os.path.join(mission_dir, d)
        if not os.path.isdir(path): continue
        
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
    
    # 2. PROCESAR PROMEDIOS POR MODELO
    target_x, target_y = None, None

    for model_idx, (model_name, paths) in enumerate(model_groups.items()):
        color = colors[model_idx % len(colors)]
        if 'no_vlm' in model_name: color = 'black'
        
        all_x, all_y = [], []
        print(f"Procesando {model_name}...")
        
        for trial_path in paths:
            try:
                df = pd.read_csv(os.path.join(trial_path, "path_2d.csv"))
                if df.empty: continue
                
                x, y = df['x_north'].to_numpy(), df['y_east'].to_numpy()
                if target_x is None and 'x_target' in df.columns:
                    target_x = df['x_target'].dropna().to_numpy()
                    target_y = df['y_target'].dropna().to_numpy()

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

        if all_x:
            mean_x, mean_y = np.mean(all_x, axis=0), np.mean(all_y, axis=0)
            std_x, std_y = np.std(all_x, axis=0), np.std(all_y, axis=0)
            
            plt.plot(mean_y, mean_x, color=color, linewidth=3, label=f"{model_name} (avg)")
            plt.fill_between(mean_y, mean_x - std_x, mean_x + std_x, color=color, alpha=0.15)
            plt.fill_betweenx(mean_x, mean_y - std_y, mean_y + std_y, color=color, alpha=0.15)

            # Puntos de inicio y fin para el promedio
            plt.scatter(mean_y[0], mean_x[0], color=color, s=150, marker='o', edgecolors='white', linewidth=2, zorder=10) # Inicio
            plt.scatter(mean_y[-1], mean_x[-1], color=color, s=150, marker='X', edgecolors='white', linewidth=2, zorder=10) # Fin

    # 3. AGREGAR RUTA "PERFECTA" (no_vlm_trial1)
    perfect_path = os.path.join(mission_dir, "no_vlm_trial1", "path_2d.csv")
    if os.path.exists(perfect_path):
        try:
            df_p = pd.read_csv(perfect_path)
            xp, yp = df_p['x_north'].to_numpy(), df_p['y_east'].to_numpy()
            dist_sq = np.diff(xp)**2 + np.diff(yp)**2
            jumps = np.where(dist_sq > 25.0)[0]
            if len(jumps) > 0: xp, yp = xp[jumps[-1] + 1:], yp[jumps[-1] + 1:]
            
            plt.plot(yp, xp, 'k:', linewidth=4, alpha=1.0, label="PERFECT BASELINE (no_vlm_trial1)")
            
            # Marcadores para la ruta perfecta también
            plt.scatter(yp[0], xp[0], color='black', s=150, marker='o', edgecolors='white', linewidth=2, zorder=10)
            plt.scatter(yp[-1], xp[-1], color='black', s=150, marker='X', edgecolors='white', linewidth=2, zorder=10)
            
            print("✅ Referencia PERFECTA añadida con marcadores.")
        except: pass

    # 4. ZOOM Y ESTILO
    if target_x is not None and len(target_x) > 0:
        plt.plot(target_y, target_x, 'k--', alpha=0.2, label="Mathematical Target")
        pad = 6.0
        plt.xlim(np.min(target_y) - pad, np.max(target_y) + pad)
        plt.ylim(np.min(target_x) - pad, np.max(target_x) + pad)

    plt.title(f"Average Degraded Trajectories vs Perfect Baseline - Mission {args.mission}", fontsize=16)
    plt.xlabel("East (m)"); plt.ylabel("North (m)")
    plt.legend(loc='upper right', fontsize='small', frameon=True)
    plt.axis('equal'); plt.grid(True, linestyle='--', alpha=0.5)
    
    output_path = os.path.join(mission_dir, f"avg_degraded_comparison_m{args.mission}.png")
    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    print(f"\n🚀 Gráfica guardada en: {output_path}")

if __name__ == "__main__":
    main()
