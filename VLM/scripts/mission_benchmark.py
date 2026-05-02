#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rcl_interfaces.msg import Log
import csv
import json
import os
import argparse
from datetime import datetime

class MissionBenchmarkNode(Node):
    def __init__(self, model_name, trial_num, mission_id, output_csv):
        super().__init__('mission_benchmark_node')
        
        self.model_name = model_name
        self.trial_num = trial_num
        self.mission_id = mission_id
        self.output_csv = output_csv
        
        self.total_queries = 0
        self.correct_actions = 0
        self.hallucinations_format = 0
        self.hallucinations_logic = 0
        self.mission_cleared = False
        self.latencies = []
        
        self.mission_state = "IDLE"
        self.is_finished = False

        # Suscripción al output estructurado del VLM (Indoor mode)
        self.create_subscription(String, '/vlm/vlm/indoor/copilot', self.indoor_copilot_cb, 10)
        
        # Suscripción a eventos crudos (para atrapar errores de formato JSON capturados por el nodo)
        self.create_subscription(Log, '/rosout', self.rosout_cb, 100)
        
        # Suscripción al estado general de la misión
        self.create_subscription(String, '/vlm/mission_status', self.status_cb, 10)

        self.get_logger().info(f"--- Benchmark Iniciado ---")
        self.get_logger().info(f"Modelo: {self.model_name} | Trial: {self.trial_num} | Misión: {self.mission_id}")
        self.get_logger().info("Esperando que empiece y termine la misión...")
        
    def rosout_cb(self, msg: Log):
        # Monitoreamos si el Advisor avisa que el VLM rompió el JSON
        if msg.name == "VlmIndoorAdvisor":
            if "VLM returned invalid JSON" in msg.msg:
                self.hallucinations_format += 1
                self.total_queries += 1
                self.get_logger().warn("¡Registrada una alucinación de formato!")
            elif "Triggering VLM" in msg.msg:
                # Opcional: contar queries de aquí o del callback real
                pass
                
    def indoor_copilot_cb(self, msg: String):
        self.total_queries += 1
        try:
            data = json.loads(msg.data)
            
            if "vlm_latency" in data:
                self.latencies.append(data["vlm_latency"])
            
            # Chequeamos si el JSON vino con al menos un subconjunto clave correcto
            expected_keys = {"line_visible", "qr_visible", "advice"}
            if not expected_keys.issubset(data.keys()):
                self.hallucinations_logic += 1
                self.get_logger().warn("JSON parseado OK pero faltan claves obligatorias (alucinación lógica)")
            else:
                self.correct_actions += 1
                
        except json.JSONDecodeError:
            pass # Ya atrapo este error por /rosout porque el nodo no publica JSONs inválidos

    def status_cb(self, msg: String):
        parts = msg.data.split('|')
        started_navigating = False
        for part in parts:
            if part.startswith('STATE:'):
                new_state = part[6:]
                if self.mission_state != new_state:
                    self.get_logger().info(f"Misión cambió de estado: {self.mission_state} -> {new_state}")
                    self.mission_state = new_state
                
                # Check for end of mission
                # We consider it cleared if it reaches the landing phase or returns to IDLE after having worked
                if new_state in ['LANDING', 'CENTERING_ON_H', 'RETURN_TO_H']:
                    self.mission_cleared = True
                    # We don't exit yet, wait for final landing if possible, or just wait a bit
                
                if new_state == 'IDLE' and self.total_queries > 50:
                    # If we are back in IDLE after many queries, we likely finished and landed
                    self.mission_cleared = True
                    self.save_and_exit()
                
                elif new_state in ['FAILSAFE', 'CRASHED', 'SAFETY_LAND']:
                    # These are usually failure or manual intervention states
                    # (Unless it's a specific test, but for benchmark it's a fail)
                    if not self.mission_cleared: # don't overwrite if we already reached landing pad
                        self.mission_cleared = False
                    self.save_and_exit()

    def save_and_exit(self):
        if self.is_finished:
            return
        self.is_finished = True
        
        avg_latency = sum(self.latencies) / len(self.latencies) if self.latencies else 0.0
        max_latency = max(self.latencies) if self.latencies else 0.0

        self.get_logger().info("\n==========================")
        self.get_logger().info(f"MISIÓN TERMINADA ({self.mission_state})")
        self.get_logger().info(f"Queries Totales:  {self.total_queries}")
        self.get_logger().info(f"Acciones Válidas: {self.correct_actions}")
        self.get_logger().info(f"Aluc. Formato:    {self.hallucinations_format}")
        self.get_logger().info(f"Aluc. Lógica:     {self.hallucinations_logic}")
        self.get_logger().info(f"Latencia Media:   {avg_latency:.3f} s")
        self.get_logger().info(f"Latencia Max:     {max_latency:.3f} s")
        self.get_logger().info("==========================\n")
        
        file_exists = os.path.isfile(self.output_csv)
        
        with open(self.output_csv, mode='a', newline='') as f:
            writer = csv.writer(f)
            if not file_exists:
                writer.writerow([
                    'timestamp', 'model', 'trial_idx', 'mission_id',
                    'total_queries', 'correct_actions', 
                    'hallucinations_format', 'hallucinations_logic', 
                    'avg_latency', 'max_latency',
                    'mission_cleared'
                ])
            
            writer.writerow([
                datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                self.model_name,
                self.trial_num,
                self.mission_id,
                self.total_queries,
                self.correct_actions,
                self.hallucinations_format,
                self.hallucinations_logic,
                round(avg_latency, 3),
                round(max_latency, 3),
                self.mission_cleared
            ])
            
        self.get_logger().info(f"Resultados guardados exitosamente en {self.output_csv}")
        
        # Generar gráfica automáticamente
        try:
            import matplotlib.pyplot as plt
            labels = ['Correct', 'Format Err', 'Logic Err']
            values = [self.correct_actions, self.hallucinations_format, self.hallucinations_logic]
            
            fig, ax = plt.subplots(figsize=(6, 4))
            bars = ax.bar(labels, values, color=['#2ca02c', '#d62728', '#ff7f0e'])
            ax.set_ylabel('Cantidad')
            ax.set_title(f'VLM Performance: {self.model_name} (Trial {self.trial_num})\nCleared: {self.mission_cleared}')
            
            for bar in bars:
                yval = bar.get_height()
                ax.text(bar.get_x() + bar.get_width()/2, yval, int(yval), ha='center', va='bottom')
                
            plot_path = os.path.join(os.path.dirname(self.output_csv), 'performance_chart.png')
            plt.tight_layout()
            plt.savefig(plot_path)
            plt.close()
            self.get_logger().info(f"Gráfica generada espectacularmente en {plot_path}")
        except ImportError:
            self.get_logger().warn("matplotlib no está instalado. Ejecuta 'pip install matplotlib' para ver las gráficas.")
        except Exception as e:
            self.get_logger().warn(f"No se pudo graficar: {e}")

        # Generar las 5 graficas de vuelo antiguas del PX4 ULG en esta misma carpeta
        mean_err = None
        max_err = None
        out_folder = os.path.dirname(self.output_csv)
        try:
            import subprocess
            plot_script = os.path.expanduser('~/VLM_UAV_Sim/ros2_ws/src/uav_simulator/scripts/plot_flight_data.py')
            self.get_logger().info("Generando las 5 gráficas de vuelo desde ULG...")
            subprocess.run(['python3', plot_script, '--out', out_folder, '--flat'], check=True)
            self.get_logger().info("Gráficas de vuelo generadas exitosamente en la carpeta de la prueba.")

            metrics_file = os.path.join(out_folder, "tracking_error_metrics.json")
            if os.path.exists(metrics_file):
                import json as _json
                with open(metrics_file, "r") as mf:
                    metrics = _json.load(mf)
                mean_err = metrics.get("mean_error", 0.0)
                max_err  = metrics.get("max_error",  0.0)
        except Exception as e:
            self.get_logger().warn(f"Fallo al generar gráficas ULG: {e}")

        # Guardar latency_vs_error_summary.csv DENTRO de la carpeta del trial
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            self.get_logger().info(f"latency_vs_error_summary.csv guardado en {out_folder}")

            # ── Actualizar MASTER GLOBAL SUMMARY ──────────────────────────
            try:
                # Find project root to place the global summary (up 2 levels from out_folder)
                results_root = os.path.dirname(os.path.dirname(out_folder))
                if os.path.basename(results_root) != 'results':
                   # fallback check if depth is different (e.g. old flat format)
                   results_root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'results')
                
                global_csv = os.path.join(results_root, 'GLOBAL_BENCHMARK_MASTER.csv')
                global_exists = os.path.isfile(global_csv)
                
                with open(global_csv, mode='a', newline='') as gf:
                    gwriter = csv.writer(gf)
                    if not global_exists:
                        gwriter.writerow([
                            'timestamp', 'model', 'mission', 'trial', 
                            'queries', 'correct', 'logic_err', 'format_err',
                            'latency_avg_s', 'latency_max_s', 
                            'track_error_mean_m', 'track_error_max_m', 
                            'cleared'
                        ])
                    
                    gwriter.writerow([
                        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                        self.model_name,
                        self.mission_id,
                        self.trial_num,
                        self.total_queries,
                        self.correct_actions,
                        self.hallucinations_logic,
                        self.hallucinations_format,
                        round(avg_latency, 3),
                        round(max_latency, 3),
                        round(mean_err, 3) if mean_err is not None else 'N/A',
                        round(max_err,  3) if max_err  is not None else 'N/A',
                        self.mission_cleared
                    ])
                self.get_logger().info(f"✓ Master Global CSV actualizado: {global_csv}")
            except Exception as ge:
                self.get_logger().warn(f"No se pudo actualizar el Master CSV: {ge}")

            # ── Gráfica Latencia vs Error de Vuelo ─────────────────────────────
            fig, ax1 = plt.subplots(figsize=(8, 5))
            ax2 = ax1.twinx()

            labels    = ['Avg Latency', 'Max Latency']
            lat_vals  = [avg_latency,   max_latency]
            x_pos     = [0, 1]

            bars1 = ax1.bar(x_pos, lat_vals, width=0.35,
                            color=['#4C72B0', '#DD8452'], label='Latency (s)')
            ax1.set_ylabel('Inference Latency (s)', color='#4C72B0')
            ax1.tick_params(axis='y', labelcolor='#4C72B0')
            ax1.set_ylim(0, max(lat_vals) * 1.4 if max(lat_vals) > 0 else 1)

            if mean_err is not None:
                err_labels = ['Mean Track. Error', 'Max Track. Error']
                err_vals   = [mean_err, max_err]
                x_pos2     = [0.35, 1.35]
                bars2 = ax2.bar(x_pos2, err_vals, width=0.35,
                                color=['#55A868', '#C44E52'], alpha=0.8,
                                label='Tracking Error (m)')
                ax2.set_ylabel('Tracking Error (m)', color='#C44E52')
                ax2.tick_params(axis='y', labelcolor='#C44E52')
                ax2.set_ylim(0, max(err_vals) * 1.4 if max(err_vals) > 0 else 1)
                for bar, val in zip(bars2, err_vals):
                    ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height(),
                             f'{val:.3f}m', ha='center', va='bottom', fontsize=9)
                all_labels = labels + err_labels
                all_x      = [b.get_x() + b.get_width()/2 for b in list(bars1) + list(bars2)]
            else:
                all_labels = labels
                all_x      = [b.get_x() + b.get_width()/2 for b in bars1]

            for bar, val in zip(bars1, lat_vals):
                ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height(),
                         f'{val:.3f}s', ha='center', va='bottom', fontsize=9)

            ax1.set_xticks([x + 0.175 for x in x_pos])
            ax1.set_xticklabels(labels)
            title = (f'Latency vs Tracking Error\n'
                     f'{self.model_name} | Trial {self.trial_num} | Mission {self.mission_id}')
            ax1.set_title(title, fontsize=11, fontweight='bold')
            fig.legend(loc='upper right', bbox_to_anchor=(0.88, 0.88))
            plt.tight_layout()
            chart_path = os.path.join(out_folder, 'latency_vs_error_chart.png')
            plt.savefig(chart_path, dpi=300)
            plt.close()
            self.get_logger().info(f"Gráfica latencia/error guardada en {chart_path}")
        except Exception as e:
            self.get_logger().warn(f"Fallo al generar gráfica latencia/error: {e}")

        # Signal ROS to exit
        raise SystemExit

def main(args=None):
    parser = argparse.ArgumentParser(description="VLM Closed-loop Benchmark Logger")
    parser.add_argument('--model', type=str, default="llama3.2-vision:11b", help="Nombre del modelo")
    parser.add_argument('--trial', type=int, default=1, help="Número de prueba")
    parser.add_argument('--mission', type=str, default="all", help="ID de misión individual (1, 2, 3, 4) o 'all'")
    parsed_args, unknown = parser.parse_known_args()
    
    # results/mission{M}/{model}_trial{N}/  — organized by mission first
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.abspath(os.path.join(script_dir, '..'))
    safe_model = parsed_args.model.replace(':', '_')
    mission_tag = f"mission{parsed_args.mission}"
    results_dir = os.path.join(project_root, 'results', mission_tag, f'{safe_model}_trial{parsed_args.trial}')
    os.makedirs(results_dir, exist_ok=True)
    out_csv = os.path.join(results_dir, 'mission_summary.csv')

    rclpy.init(args=args)
    node = MissionBenchmarkNode(parsed_args.model, parsed_args.trial, parsed_args.mission, out_csv)
    
    try:
        from rclpy.executors import ExternalShutdownException
    except ImportError:
        ExternalShutdownException = KeyboardInterrupt

    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except (KeyboardInterrupt, ExternalShutdownException):
        # Save on Ctrl+C manually if user aborts
        node.save_and_exit()
        
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
