import os
import re
import argparse
import json
import pandas as pd
import matplotlib
matplotlib.use('Agg') # Backend no interactivo
import matplotlib.pyplot as plt
import numpy as np

def main():
    parser = argparse.ArgumentParser(description="Genera gráficas comparativas 'Cross-Model' exclusivas para DEGRADED tests.")
    parser.add_argument('--mission', type=str, required=True, help="ID de la misión (ej: 1, 2)")
    args = parser.parse_args()

    mission_dir = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission{args.mission}'

    if not os.path.exists(mission_dir):
        print(f"Error: No se encontró la carpeta mission{args.mission}")
        return

    # 1. Identificar carpetas degraded y agrupar por modelo
    model_groups = {}
    pattern = re.compile(r'^(.+)_degraded_trial(\d+)$')
    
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
        print(f"No se encontraron datos degraded válidos en mission{args.mission}")
        return

    plt.style.use('ggplot')
    colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']

    # === CHART 1: Cross-Model Trajectory (Degraded) ===
    plt.figure(figsize=(12, 10))
    error_data = []
    benchmark_data = {}

    for idx, (model_name, paths) in enumerate(model_groups.items()):
        color = 'black' if 'no_vlm' in model_name else colors[idx % len(colors)]
        label_added = False
        all_mean_errs = []
        all_max_errs = []

        for trial_path in paths:
            # Trajectory Plot
            csv_file = os.path.join(trial_path, "path_2d.csv")
            try:
                df = pd.read_csv(csv_file)
                if df.empty: continue
                
                # Convertir a numpy para evitar errores de indexación de Pandas 2.0+
                x = df['x_north'].to_numpy()
                y = df['y_east'].to_numpy()

                # Limpiar salto inicial del EKF (distancia al origen > 5m)
                # O detectar saltos bruscos entre puntos
                diff_x = np.diff(x)
                diff_y = np.diff(y)
                dist_sq = diff_x**2 + diff_y**2
                jumps = np.where(dist_sq > 25.0)[0]
                
                if len(jumps) > 0:
                    start_idx = jumps[-1] + 1
                    x = x[start_idx:]
                    y = y[start_idx:]
                
                if len(x) > 0:
                    plt.plot(y, x, color=color, alpha=0.6, linewidth=1.5,
                             label=model_name if not label_added else "_nolegend_")
                    label_added = True
            except Exception as e:
                print(f"Error en trayectoria {model_name}: {e}")

            # Collect Tracking Errors
            metrics_file = os.path.join(trial_path, "tracking_error_metrics.json")
            if os.path.exists(metrics_file):
                try:
                    with open(metrics_file, 'r') as f:
                        m = json.load(f)
                        all_mean_errs.append(m.get('mean_error', 0))
                        all_max_errs.append(m.get('max_error', 0))
                except: pass
            
            # Collect Benchmark Summary
            summary_file = os.path.join(trial_path, "mission_summary.csv")
            if os.path.exists(summary_file):
                try:
                    sdf = pd.read_csv(summary_file)
                    if not sdf.empty:
                        benchmark_data.setdefault(model_name, []).append(sdf.iloc[0].to_dict())
                except: pass

        if all_mean_errs:
            error_data.append({
                'Model': model_name,
                'Mean Error': np.mean(all_mean_errs),
                'Std Mean': np.std(all_mean_errs),
                'Max Error': np.mean(all_max_errs),
                'N': len(all_mean_errs)
            })

    plt.title(f"Cross-Model DEGRADED Trajectory — Mission {args.mission}", fontsize=14, fontweight='bold')
    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.legend(loc='best')
    plt.axis('equal')
    plt.grid(True, linestyle='--', alpha=0.6)
    
    out_img1 = os.path.join(mission_dir, f'cross_model_trajectory_degraded_m{args.mission}.png')
    plt.savefig(out_img1, dpi=300)
    plt.close()

    # === CHART 2: Error Bars (Degraded) ===
    if error_data:
        err_df = pd.DataFrame(error_data)
        fig, ax = plt.subplots(figsize=(10, 6))
        x_pos = np.arange(len(err_df['Model']))
        width = 0.35
        ax.bar(x_pos - width/2, err_df['Mean Error'], width, yerr=err_df['Std Mean'], capsize=5, label='Mean Error (m)', color='#4C72B0')
        ax.bar(x_pos + width/2, err_df['Max Error'], width, label='Max Error (m)', color='#C44E52', alpha=0.7)
        ax.set_xticks(x_pos)
        ax.set_xticklabels(err_df['Model'], rotation=15)
        ax.set_title(f"Tracking Error in DEGRADED Scenarios — Mission {args.mission}")
        ax.legend()
        plt.savefig(os.path.join(mission_dir, f'cross_model_errors_degraded_m{args.mission}.png'), dpi=300)
        plt.close()

    # === CHART 3: Latency (Degraded) ===
    if benchmark_data:
        lat_rows = []
        for model_name, rows in benchmark_data.items():
            lats = [r.get('avg_latency', 0) for r in rows if r.get('avg_latency', 0) > 0]
            if lats:
                lat_rows.append({
                    'Model': model_name,
                    'Avg Latency': np.mean(lats),
                    'Std': np.std(lats)
                })
        if lat_rows:
            lat_df = pd.DataFrame(lat_rows)
            plt.figure(figsize=(10, 6))
            plt.bar(lat_df['Model'], lat_df['Avg Latency'], yerr=lat_df['Std'], capsize=5, color='#DD8452')
            plt.title(f"VLM Latency in DEGRADED Scenarios — Mission {args.mission}")
            plt.ylabel("Latency (s)")
            plt.savefig(os.path.join(mission_dir, f'cross_model_latency_degraded_m{args.mission}.png'), dpi=300)
            plt.close()

    # === CHART 4: Quality/Hallucinations (Degraded) ===
    vlm_only = {k: v for k, v in benchmark_data.items() if 'no_vlm' not in k}
    if vlm_only:
        hall_rows = []
        for model_name, rows in vlm_only.items():
            total = np.mean([r.get('total_queries', 1) for r in rows])
            correct = np.mean([r.get('correct_actions', 0) for r in rows])
            logic_err = np.mean([r.get('hallucinations_logic', 0) for r in rows])
            hall_rows.append({
                'Model': model_name,
                'Success (%)': (correct/total)*100 if total > 0 else 0,
                'Logic Error (%)': (logic_err/total)*100 if total > 0 else 0
            })
        if hall_rows:
            hall_df = pd.DataFrame(hall_rows)
            ax = hall_df.plot(x='Model', kind='bar', stacked=True, figsize=(10,6), color=['#55A868', '#C44E52'])
            plt.title(f"VLM Success vs Hallucination (DEGRADED) — Mission {args.mission}")
            plt.ylabel("Percentage (%)")
            plt.savefig(os.path.join(mission_dir, f'cross_model_hallucinations_degraded_m{args.mission}.png'), dpi=300)
            plt.close()

    print(f"✓ All DEGRADED cross-model charts saved in {mission_dir}")

if __name__ == '__main__':
    main()
