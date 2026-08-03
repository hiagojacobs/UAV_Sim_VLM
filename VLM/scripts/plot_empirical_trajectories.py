import os
import re
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

def main():
    mission_dir = '/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/mission1'
    out_dir = '/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/figs'
    os.makedirs(out_dir, exist_ok=True)
    
    # Identify base models
    pattern = re.compile(r'^(.+?)(_degraded|_stress|_constrained|_trial)')
    model_groups = {} # base_model -> {'normal': [], 'constrained': []}
    
    for d in sorted(os.listdir(mission_dir)):
        path = os.path.join(mission_dir, d)
        if not os.path.isdir(path) or not os.path.exists(os.path.join(path, "path_2d.csv")):
            continue
            
        m = pattern.search(d)
        if m:
            base_model = m.group(1)
        else:
            base_model = d
            
        if base_model not in model_groups:
            model_groups[base_model] = {'normal': [], 'constrained': []}
            
        if 'constrained' in d:
            model_groups[base_model]['constrained'].append(path)
        else:
            model_groups[base_model]['normal'].append(path)

    base_models = ['no_vlm', 'moondream', 'llava-llama3', 'llama3.2-vision_11b']
    
    for model in base_models:
        if model not in model_groups:
            continue
            
        plt.style.use('ggplot')
        fig, ax = plt.subplots(figsize=(10, 8))
        
        def sort_key(p):
            m = re.search(r'trial(\d+)', p)
            return int(m.group(1)) if m else 0
            
        pure_normals = sorted([p for p in model_groups[model]['normal'] if 'degraded' not in p], key=sort_key)
        degraded_or_consts = sorted(model_groups[model]['constrained'] + [p for p in model_groups[model]['normal'] if 'degraded' in p], key=sort_key)
        
        normals = pure_normals[:5]
        consts = degraded_or_consts[:5]
        all_trials = normals + consts
        
        if not all_trials:
            plt.close()
            continue
            
        colors = plt.cm.tab10.colors
        
        custom_handles = []
        custom_labels = []
        
        for idx, trial_path in enumerate(all_trials):
            csv_file = os.path.join(trial_path, "path_2d.csv")
            try:
                df = pd.read_csv(csv_file)
                
                trial_name = os.path.basename(trial_path)
                display_label = trial_name.replace('degraded', 'constrained')
                color = colors[idx % len(colors)]
                
                linestyle = '-'
                
                ax.plot(
                    df['y_east'].values, df['x_north'].values,
                    linestyle=linestyle, color=color, linewidth=2.0, alpha=0.8, zorder=5
                )
                from matplotlib.lines import Line2D
                custom_handles.append(Line2D([0], [0], color=color, lw=2.0, linestyle=linestyle))
                custom_labels.append(display_label)

            except Exception as e:
                print(f"ERROR plotting {trial_path}: {e}")
                
        # Inject ONE pure no_vlm baseline trial as reference into this model's graph
        if 'no_vlm' in model_groups:
            pure_baselines = [p for p in model_groups['no_vlm']['normal'] if 'degraded' not in p and 'constrained' not in p]
            if pure_baselines:
                csv_file = os.path.join(pure_baselines[0], "path_2d.csv")
                try:
                    df = pd.read_csv(csv_file)
                    dist = np.sqrt(df['x_north'].diff()**2 + df['y_east'].diff()**2)
                    jumps = dist[dist > 2.0].index
                    if len(jumps) > 0:
                        df = df.loc[jumps[-1]:]
                    
                    trial_name = os.path.basename(pure_baselines[0])
                    ax.plot(
                        df['y_east'].values, df['x_north'].values,
                        linestyle='--', color='#555555', linewidth=1.5, alpha=0.9, zorder=10
                    )
                    from matplotlib.lines import Line2D
                    custom_handles.append(Line2D([0], [0], color='#555555', lw=1.5, linestyle='--'))
                    custom_labels.append("Ideal Path")
                except Exception as e:
                    pass

        ax.set_xlabel('Y (East) [m]', fontsize=12)
        ax.set_ylabel('X (North) [m]', fontsize=12)
        
        disp_name = model.replace('_', ' ').title()
        ax.set_title(f'Individual Path Tracking: {disp_name}\n(Normal vs Constrained)', fontsize=14, fontweight='bold')
        
        # Legend inside top-left
        ax.legend(handles=custom_handles, labels=custom_labels, loc='upper left', fontsize=9, frameon=True, ncol=1, facecolor='white', framealpha=0.85)
        ax.axis('equal')
        
        plt.tight_layout()
        out_img = os.path.join(out_dir, f'empirical_traj_comparison_{model}.png')
        plt.savefig(out_img, dpi=300, bbox_inches='tight')
        plt.close()
        print(f"✓ Saved Empirical Plot: {out_img}")

if __name__ == '__main__':
    main()
