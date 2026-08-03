import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

def main():
    master_csv = '/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/GLOBAL_BENCHMARK_MASTER.csv'
    mission_dir = '/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission1'
    out_dir = '/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/figs'
    os.makedirs(out_dir, exist_ok=True)
    
    # Read the master register to classify trials by Stress vs Normal
    import csv
    data = []
    try:
        with open(master_csv, 'r') as f:
            reader = csv.reader(f)
            next(reader, None) # skip header
            for row in reader:
                if not row or len(row) < 13: continue
                try:
                    data.append({
                        'mission': row[2].strip(),
                        'model': row[1].replace(':', '_'),
                        'trial': row[3].strip(),
                        'queries': int(row[4]),
                        'duration_s': float(row[15]) if len(row) >= 16 else 180.0,
                    })
                except Exception as e:
                    pass
        master_df = pd.DataFrame(data)
    except Exception as e:
        print(f"Error parsing master csv: {e}")
        return
        
    master_df = master_df[(master_df['mission'].astype(str) == '1') | (master_df['mission'].astype(str) == 'all')]
    master_df = master_df[~master_df['model'].str.contains('degraded')]
    
    # Drop rows that don't have duration or queries computed properly
    if 'duration_s' not in master_df.columns:
        print("duration_s not found")
        return
        
    master_df = master_df[(master_df['queries'] > 0) & (master_df['duration_s'] > 0)]
    master_df['computed_interval'] = master_df['duration_s'] / master_df['queries']
    
    base_models = ['moondream', 'llava-llama3', 'llama3.2-vision:11b']
    
    for base_model in base_models:
        df_model = master_df[master_df['model'] == base_model]
        
        if df_model.empty:
            continue
            
        # Group them!
        # Normal flights usually only query the VLM 10-30 times in a 300s flight (interval > 5s)
        # Stress flights (specifically the hardest ones) query every 2s (interval <= 2.5s)
        normal_trials = df_model[df_model['computed_interval'] > 5.0]['trial'].astype(str).tolist()
        stress_trials = df_model[df_model['computed_interval'] <= 3.5]['trial'].astype(str).tolist()
        
        # Now find their trajectory paths
        normal_paths = []
        stress_paths = []
        
        model_folder_prefix = base_model.replace(':', '_')
        
        for trial in normal_trials:
            path = os.path.join(mission_dir, f"{model_folder_prefix}_trial{trial}", "path_2d.csv")
            if os.path.exists(path):
                normal_paths.append(path)
                
        for trial in stress_trials:
            path = os.path.join(mission_dir, f"{model_folder_prefix}_trial{trial}", "path_2d.csv")
            if os.path.exists(path):
                stress_paths.append(path)
                
        print(f"[{base_model}] Normal runs found: {len(normal_paths)}")
        print(f"[{base_model}] Stress runs found: {len(stress_paths)}")
        
        if not normal_paths and not stress_paths:
            continue
            
        plt.style.use('ggplot')
        fig, ax = plt.subplots(figsize=(10, 8))
        
        # We will also pull the pure no_vlm line for reference
        baseline_path = None
        no_vlm_df = master_df[master_df['model'] == 'no_vlm']
        if not no_vlm_df.empty:
            first_trial = no_vlm_df.iloc[0]['trial']
            baseline_path = os.path.join(mission_dir, f"no_vlm_trial{first_trial}", "path_2d.csv")
            
        if baseline_path and os.path.exists(baseline_path):
            try:
                df = pd.read_csv(baseline_path)
                dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                jumps = dist[dist > 2.0].index
                if len(jumps) > 0:
                    df = df.loc[jumps[-1]:]
                ax.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle='--', color='black', linewidth=3.5, alpha=0.65, zorder=10,
                    label="Basic CV Reference (No VLM)"
                )
            except Exception:
                pass
                
        # Draw Normal Trails (Blue Solid)
        normal_added = False
        for p in normal_paths:
            try:
                df = pd.read_csv(p)
                dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                jumps = dist[dist > 2.0].index
                if len(jumps) > 0:
                    df = df.loc[jumps[-1]:]
                    
                ax.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle='-', color='#4C72B0', linewidth=2.0, alpha=0.6, zorder=5,
                    label="Normal VLM Flight" if not normal_added else "_nolegend_"
                )
                normal_added = True
            except Exception:
                pass
                
        # Draw Stress Trails (Red Solid)
        stress_added = False
        for p in stress_paths:
            try:
                df = pd.read_csv(p)
                dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                jumps = dist[dist > 2.0].index
                if len(jumps) > 0:
                    df = df.loc[jumps[-1]:]
                    
                ax.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle='-', color='#C44E52', linewidth=2.0, alpha=0.6, zorder=5,
                    label="Aggressive Stress Flight (2-3s interval)" if not stress_added else "_nolegend_"
                )
                stress_added = True
            except Exception:
                pass
                
        ax.set_xlabel('Y (East) [m]', fontsize=12)
        ax.set_ylabel('X (North) [m]', fontsize=12)
        
        disp_name = base_model.replace(':', '_').replace('_', ' ').title()
        ax.set_title(f'Empirical Trajectory Deviation: {disp_name}\n(Normal Flight vs System Stress-Test Saturation)', fontsize=14, fontweight='bold')
        ax.legend(loc='lower center', bbox_to_anchor=(0.5, -0.15), fontsize=10, frameon=True, ncol=2)
        ax.axis('equal')
        
        plt.tight_layout()
        out_img = os.path.join(out_dir, f'empirical_stress_traj_{model_folder_prefix}.png')
        plt.savefig(out_img, dpi=300, bbox_inches='tight')
        plt.close()
        print(f"✓ Saved Empirical Plot: {out_img}")

if __name__ == '__main__':
    main()
