import os
import re
import argparse
import json
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

def main():
    parser = argparse.ArgumentParser(description="Gera gráficas comparativas entre modelos en la misma misión.")
    parser.add_argument('--mission', type=str, required=True, help="ID de la misión a comparar (ej: 1, 2)")
    args = parser.parse_args()

    mission_dir = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission{args.mission}'

    if not os.path.exists(mission_dir):
        print(f"Error: No se encontró la carpeta para la misión {args.mission} en {mission_dir}")
        return

    print(f"==============================================")
    print(f"🔍 Analyzing trials for MISSION {args.mission}")
    print(f"==============================================")

    # Agrupar carpetas por modelo (sin el _trialN)
    model_groups = {}  # { model_name: [path1, path2, ...] }
    pattern = re.compile(r'^(.+)_trial(\d+)$')
    for d in sorted(os.listdir(mission_dir)):
        path = os.path.join(mission_dir, d)
        if not os.path.isdir(path):
            continue
        if not os.path.exists(os.path.join(path, "path_2d.csv")):
            continue
        m = pattern.match(d)
        if m:
            model_name = m.group(1)
        else:
            model_name = d
        model_groups.setdefault(model_name, []).append(path)

    if not model_groups:
        print("No path CSV files found (path_2d.csv).")
        print("Make sure to run ./run_vlm_experiment.sh first to generate updated CSVs.")
        return

    print(f"Models found: {list(model_groups.keys())}")
    for m, paths in model_groups.items():
        print(f"  {m}: {len(paths)} trial(s)")

    plt.style.use('ggplot')
    colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b', '#e377c2']

    # === Gráfica 1: Comparativa de Trayectorias 2D ===
    plt.figure(figsize=(12, 10))

    error_data = []  # Para la gráfica 2

    for idx, (model_name, paths) in enumerate(model_groups.items()):
        color = 'black' if ('no_vlm' in model_name or 'baseline' in model_name) else colors[idx % len(colors)]
        is_baseline = 'no_vlm' in model_name or 'baseline' in model_name

        all_mean_errors = []
        all_max_errors = []
        label_added = False

        for trial_path in paths:
            csv_file = os.path.join(trial_path, "path_2d.csv")
            try:
                df = pd.read_csv(csv_file)
                # Filtrar el salto inicial del EKF (teleport 0,0 -> spawn)
                dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                jumps = dist[dist > 2.0].index
                if len(jumps) > 0:
                    df = df.loc[jumps[-1]:]

                label = f'{model_name} (Baseline)' if is_baseline else model_name
                alpha = 0.85 if is_baseline else 0.45
                lw = 2.5 if is_baseline else 1.5

                # Primera línea con label, el resto sin (para no duplicar leyenda)
                plt.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle='--' if is_baseline else '-',
                    color=color,
                    label=label if not label_added else '_nolegend_',
                    linewidth=lw,
                    alpha=alpha
                )
                label_added = True

            except Exception as e:
                print(f"  [WARN] Could not read {csv_file}: {e}")

            # Error metrics for bar chart
            metrics_file = os.path.join(trial_path, "tracking_error_metrics.json")
            if os.path.exists(metrics_file):
                with open(metrics_file, 'r') as f:
                    metrics = json.load(f)
                    all_mean_errors.append(metrics.get('mean_error', 0))
                    all_max_errors.append(metrics.get('max_error', 0))

        if all_mean_errors:
            error_data.append({
                'Model': model_name,
                'Mean Error': np.mean(all_mean_errors),
                'Std Mean': np.std(all_mean_errors),
                'Max Error': np.mean(all_max_errors),
                'Std Max': np.std(all_max_errors),
                'N Trials': len(all_mean_errors)
            })

    plt.xlabel('Y (East) [m]', fontsize=12)
    plt.ylabel('X (North) [m]', fontsize=12)
    plt.title(f'Cross-Model 2D Path Tracking — Mission {args.mission}\n(All trials overlaid per model)', fontsize=13, fontweight='bold')
    plt.legend(loc='lower left', fontsize=10, frameon=True)
    plt.axis('equal')
    plt.tight_layout()

    out_img1 = os.path.join(mission_dir, f'cross_model_trajectory_m{args.mission}.png')
    plt.savefig(out_img1, dpi=300)
    plt.close()
    print(f"✓ Saved: {out_img1}")

    # === Chart 2: Grouped bar chart with standard deviation ===
    if error_data:
        err_df = pd.DataFrame(error_data)

        fig, ax = plt.subplots(figsize=(10, 6))
        x = np.arange(len(err_df['Model']))
        width = 0.35

        ax.bar(x - width/2, err_df['Mean Error'], width,
               yerr=err_df['Std Mean'], capsize=5,
               label='Mean Tracking Error (m)', color='#4C72B0', alpha=0.9)
        ax.bar(x + width/2, err_df['Max Error'], width,
               yerr=err_df['Std Max'], capsize=5,
               label='Average Max Error (m)', color='#C44E52', alpha=0.9)

        ax.set_ylabel('Error Distance (m)', fontsize=12)
        ax.set_title(f'Tracking Error by Model — Mission {args.mission}\n(Mean ± Std. Dev. across all trials)', fontsize=13, fontweight='bold')
        ax.set_xticks(x)
        ax.set_xticklabels(err_df['Model'], rotation=20, ha='right')
        ax.legend()

        for i, row in err_df.iterrows():
            ax.text(i - width/2, row['Mean Error'] + row['Std Mean'] + 0.02,
                    f"{row['Mean Error']:.3f}m\n(n={int(row['N Trials'])})", ha='center', fontsize=8)
            ax.text(i + width/2, row['Max Error'] + row['Std Max'] + 0.02,
                    f"{row['Max Error']:.3f}m", ha='center', fontsize=8)

        plt.tight_layout()
        out_img2 = os.path.join(mission_dir, f'cross_model_errors_m{args.mission}.png')
        plt.savefig(out_img2, dpi=300)
        plt.close()
    print(f"✓ Saved: {out_img2}")

    # === Chart 3: All individual trials — every run labeled separately ===
    plt.figure(figsize=(13, 10))
    all_trial_colors = plt.cm.tab20.colors  # 20 distinct colors

    trial_idx = 0
    for model_name, paths in model_groups.items():
        is_baseline = 'no_vlm' in model_name or 'baseline' in model_name
        for trial_path in sorted(paths):
            trial_label = os.path.basename(trial_path)
            csv_file = os.path.join(trial_path, "path_2d.csv")
            try:
                df = pd.read_csv(csv_file)
                dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                jumps = dist[dist > 2.0].index
                if len(jumps) > 0:
                    df = df.loc[jumps[-1]:]

                color = 'black' if is_baseline else all_trial_colors[trial_idx % len(all_trial_colors)]
                plt.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle='--' if is_baseline else '-',
                    color=color,
                    label=trial_label,
                    linewidth=2.0 if is_baseline else 1.4,
                    alpha=0.9 if is_baseline else 0.75
                )
                trial_idx += 1
            except Exception as e:
                print(f"  [WARN] Could not read {csv_file}: {e}")

    plt.xlabel('Y (East) [m]', fontsize=12)
    plt.ylabel('X (North) [m]', fontsize=12)
    plt.title(f'All Individual Trials — Mission {args.mission}', fontsize=14, fontweight='bold')
    plt.legend(loc='lower left', fontsize=8, frameon=True, ncol=2)
    plt.axis('equal')
    plt.tight_layout()

    out_img3 = os.path.join(mission_dir, f'all_trials_trajectory_m{args.mission}.png')
    plt.savefig(out_img3, dpi=300)
    plt.close()
    print(f"✓ Saved: {out_img3}")

    # === Collect benchmark data from mission_summary.csv per trial ===
    benchmark_data = {}  # { model_name: [row_dicts] }
    for model_name, paths in model_groups.items():
        rows = []
        for trial_path in paths:
            summary_file = os.path.join(trial_path, "mission_summary.csv")
            if os.path.exists(summary_file):
                try:
                    sdf = pd.read_csv(summary_file)
                    if len(sdf) > 0:
                        rows.append(sdf.iloc[0].to_dict())
                except Exception:
                    pass
        if rows:
            benchmark_data[model_name] = rows

    # === Chart 4: Latency Comparison by Model ===
    if benchmark_data:
        lat_rows = []
        for model_name, rows in benchmark_data.items():
            avg_lats = [r.get('avg_latency', 0) for r in rows]
            max_lats = [r.get('max_latency', 0) for r in rows]
            lat_rows.append({
                'Model': model_name,
                'Avg Latency': np.mean(avg_lats),
                'Std Avg': np.std(avg_lats),
                'Avg Max Latency': np.mean(max_lats),
                'Std Max': np.std(max_lats),
                'N': len(rows)
            })

        lat_df = pd.DataFrame(lat_rows)

        fig, ax = plt.subplots(figsize=(10, 6))
        x = np.arange(len(lat_df['Model']))
        width = 0.35

        ax.bar(x - width/2, lat_df['Avg Latency'], width,
               yerr=lat_df['Std Avg'], capsize=5,
               label='Mean Inference Latency (s)', color='#4C72B0', alpha=0.9)
        ax.bar(x + width/2, lat_df['Avg Max Latency'], width,
               yerr=lat_df['Std Max'], capsize=5,
               label='Average Peak Latency (s)', color='#DD8452', alpha=0.9)

        ax.set_ylabel('Latency (seconds)', fontsize=12)
        ax.set_title(f'VLM Inference Latency by Model — Mission {args.mission}\n(Mean ± Std. Dev. across all trials)', fontsize=13, fontweight='bold')
        ax.set_xticks(x)
        ax.set_xticklabels(lat_df['Model'], rotation=20, ha='right')
        ax.legend()

        for i, row in lat_df.iterrows():
            ax.text(i - width/2, row['Avg Latency'] + row['Std Avg'] + 0.05,
                    f"{row['Avg Latency']:.2f}s\n(n={int(row['N'])})", ha='center', fontsize=8)
            ax.text(i + width/2, row['Avg Max Latency'] + row['Std Max'] + 0.05,
                    f"{row['Avg Max Latency']:.2f}s", ha='center', fontsize=8)

        plt.tight_layout()
        out_img4 = os.path.join(mission_dir, f'cross_model_latency_m{args.mission}.png')
        plt.savefig(out_img4, dpi=300)
        plt.close()
        print(f"✓ Saved: {out_img4}")

    # === Chart 5: Hallucination Rate by Model ===
    # Only for VLM models (skip no_vlm since it has 0 queries)
    vlm_bench = {k: v for k, v in benchmark_data.items() if 'no_vlm' not in k and 'baseline' not in k}
    if vlm_bench:
        hall_rows = []
        for model_name, rows in vlm_bench.items():
            total_queries = [r.get('total_queries', 0) for r in rows]
            correct = [r.get('correct_actions', 0) for r in rows]
            fmt_err = [r.get('hallucinations_format', 0) for r in rows]
            logic_err = [r.get('hallucinations_logic', 0) for r in rows]

            avg_total = np.mean(total_queries) if np.mean(total_queries) > 0 else 1
            hall_rows.append({
                'Model': model_name,
                'Correct (%)': (np.mean(correct) / avg_total) * 100,
                'Format Error (%)': (np.mean(fmt_err) / avg_total) * 100,
                'Logic Error (%)': (np.mean(logic_err) / avg_total) * 100,
                'Avg Queries': avg_total,
                'N': len(rows)
            })

        hall_df = pd.DataFrame(hall_rows)

        fig, ax = plt.subplots(figsize=(10, 6))
        x = np.arange(len(hall_df['Model']))
        width = 0.25

        ax.bar(x - width, hall_df['Correct (%)'], width,
               label='Correct Actions (%)', color='#55A868', alpha=0.9)
        ax.bar(x, hall_df['Format Error (%)'], width,
               label='Format Hallucinations (%)', color='#DD8452', alpha=0.9)
        ax.bar(x + width, hall_df['Logic Error (%)'], width,
               label='Logic Hallucinations (%)', color='#C44E52', alpha=0.9)

        ax.set_ylabel('Percentage of Total Queries (%)', fontsize=12)
        ax.set_title(f'VLM Response Quality by Model — Mission {args.mission}\n(Averaged across all trials)', fontsize=13, fontweight='bold')
        ax.set_xticks(x)
        ax.set_xticklabels(hall_df['Model'], rotation=20, ha='right')
        ax.legend()

        for i, row in hall_df.iterrows():
            ax.text(i - width, row['Correct (%)'] + 1,
                    f"{row['Correct (%)']:.1f}%", ha='center', fontsize=8)
            ax.text(i, row['Format Error (%)'] + 1,
                    f"{row['Format Error (%)']:.1f}%", ha='center', fontsize=8)
            ax.text(i + width, row['Logic Error (%)'] + 1,
                    f"{row['Logic Error (%)']:.1f}%\n(n={int(row['N'])})", ha='center', fontsize=8)

        plt.tight_layout()
        out_img5 = os.path.join(mission_dir, f'cross_model_hallucinations_m{args.mission}.png')
        plt.savefig(out_img5, dpi=300)
        plt.close()
        print(f"✓ Saved: {out_img5}")

    print("\nCross-model analysis completed successfully!")

if __name__ == '__main__':
    main()
