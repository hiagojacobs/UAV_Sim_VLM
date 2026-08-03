import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import csv

data = []
with open('/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/GLOBAL_BENCHMARK_MASTER.csv', 'r') as f:
    reader = csv.reader(f)
    next(reader, None) # skip header
    for row in reader:
        if not row or len(row) < 13: continue
        try:
            data.append({
                'model': row[1],
                'queries': int(row[4]),
                'latency_avg_s': float(row[8]),
                'track_error_mean_m': float(row[10]),
                'cleared': row[12].strip().lower() == 'true',
                'duration_s': float(row[15]) if len(row) >= 16 else 0.0,
                'trial': row[3]
            })
        except Exception:
            pass

df = pd.DataFrame(data)

models_to_test = ['llama3.2-vision:11b', 'llava-llama3', 'moondream']

for target_model in models_to_test:
    df_model = df[(df['model'].str.contains(target_model)) & (df['queries'] > 0) & (df['duration_s'] > 0)].copy()
    
    if df_model.empty:
        print(f"Skipping {target_model}: No valid queries/duration found.")
        continue

    df_model['est_interval'] = df_model['duration_s'] / df_model['queries']

    def bin_interval(val):
        bins = [2, 5, 10, 15, 30]
        return min(bins, key=lambda x: abs(x - val))

    df_model['interval_bin'] = df_model['est_interval'].apply(bin_interval)

    grouped = df_model.groupby('interval_bin').agg(
        success_rate=('cleared', 'mean'),
        track_error=('track_error_mean_m', lambda x: x.mean(skipna=True)),
        count=('trial', 'count')
    ).reset_index()

    grouped['success_rate'] *= 100
    grouped = grouped.sort_values('interval_bin')

    fig, ax1 = plt.subplots(figsize=(9, 6))

    color1 = '#e74c3c'
    ax1.set_xlabel('VLM Query Interval (seconds)', fontsize=12, fontweight='bold')
    ax1.set_ylabel('Mean Tracking Error (meters)', color=color1, fontsize=12, fontweight='bold')
    line1 = ax1.plot(grouped['interval_bin'].values, grouped['track_error'].values, color=color1, marker='o', markersize=8, linewidth=2.5, label='Tracking Error (m)')
    ax1.tick_params(axis='y', labelcolor=color1)
    ax1.grid(True, linestyle='--', alpha=0.6)

    ax2 = ax1.twinx()  
    color2 = '#2980b9'
    ax2.set_ylabel('Mission Success Rate (%)', color=color2, fontsize=12, fontweight='bold')
    line2 = ax2.plot(grouped['interval_bin'].values, grouped['success_rate'].values, color=color2, marker='s', markersize=8, linestyle='--', linewidth=2.5, label='Success Rate (%)')
    ax2.tick_params(axis='y', labelcolor=color2)
    ax2.set_ylim(-5, 105)

    human_name = target_model.replace(':', '_')
    plt.title(f'VLM Stress Test: Impact of Query Frequency on Flight Stability\nModel: {target_model}', fontsize=14, pad=15)
    fig.tight_layout()

    lns = line1 + line2
    labs = [l.get_label() for l in lns]
    ax1.legend(lns, labs, loc='center right', bbox_to_anchor=(0.95, 0.5))

    out_path_png = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/stress_test_{human_name}.png'
    out_path_pdf = f'/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/stress_test_{human_name}.pdf'
    plt.savefig(out_path_png, dpi=300, bbox_inches='tight')
    plt.savefig(out_path_pdf, format='pdf', bbox_inches='tight')
    plt.close()
    print(f"[{target_model}] Stress test chart saved to: {out_path_pdf}")
