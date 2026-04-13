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
    def __init__(self, model_name, trial_num, output_csv):
        super().__init__('mission_benchmark_node')
        
        self.model_name = model_name
        self.trial_num = trial_num
        self.output_csv = output_csv
        
        self.total_queries = 0
        self.correct_actions = 0
        self.hallucinations_format = 0
        self.hallucinations_logic = 0
        self.mission_cleared = False
        
        self.mission_state = "IDLE"
        self.is_finished = False

        # Suscripción al output estructurado del VLM (Indoor mode)
        self.create_subscription(String, '/vlm/vlm/indoor/copilot', self.indoor_copilot_cb, 10)
        
        # Suscripción a eventos crudos (para atrapar errores de formato JSON capturados por el nodo)
        self.create_subscription(Log, '/rosout', self.rosout_cb, 100)
        
        # Suscripción al estado general de la misión
        self.create_subscription(String, '/vlm/mission_status', self.status_cb, 10)

        self.get_logger().info(f"--- Benchmark Iniciado ---")
        self.get_logger().info(f"Modelo: {self.model_name} | Trial: {self.trial_num}")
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
        for part in parts:
            if part.startswith('STATE:'):
                new_state = part[6:]
                if self.mission_state != new_state:
                    self.mission_state = new_state
                    self.get_logger().info(f"Misión cambió de estado: {new_state}")
                
                # Check for end of mission
                if new_state in ['LANDED', 'RTL_H', 'FINISHED']:
                    self.mission_cleared = True
                    self.save_and_exit()
                elif new_state in ['FAILSAFE', 'CRASHED']:
                    self.mission_cleared = False
                    self.save_and_exit()

    def save_and_exit(self):
        if self.is_finished:
            return
        self.is_finished = True
        
        self.get_logger().info("\n==========================")
        self.get_logger().info(f"MISIÓN TERMINADA ({self.mission_state})")
        self.get_logger().info(f"Queries Totales:  {self.total_queries}")
        self.get_logger().info(f"Acciones Válidas: {self.correct_actions}")
        self.get_logger().info(f"Aluc. Formato:    {self.hallucinations_format}")
        self.get_logger().info(f"Aluc. Lógica:     {self.hallucinations_logic}")
        self.get_logger().info("==========================\n")
        
        file_exists = os.path.isfile(self.output_csv)
        
        with open(self.output_csv, mode='a', newline='') as f:
            writer = csv.writer(f)
            if not file_exists:
                writer.writerow([
                    'timestamp', 'model', 'trial_idx', 
                    'total_queries', 'correct_actions', 
                    'hallucinations_format', 'hallucinations_logic', 
                    'mission_cleared'
                ])
            
            writer.writerow([
                datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                self.model_name,
                self.trial_num,
                self.total_queries,
                self.correct_actions,
                self.hallucinations_format,
                self.hallucinations_logic,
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
        try:
            import subprocess
            plot_script = os.path.expanduser('~/VLM_UAV_Sim/ros2_ws/src/uav_simulator/scripts/plot_flight_data.py')
            out_folder = os.path.dirname(self.output_csv)
            self.get_logger().info("Generando las 5 gráficas de vuelo antiguas desde ULG...")
            subprocess.run(['python3', plot_script, '--out', out_folder, '--flat'], check=True)
            self.get_logger().info("Gráficas de vuelo generadas exitosamente en la carpeta de la prueba.")
        except Exception as e:
            self.get_logger().warn(f"Fallo al intentar generar las gráficas del simulador: {e}")

        # Signal ROS to exit
        raise SystemExit

def main(args=None):
    parser = argparse.ArgumentParser(description="VLM Closed-loop Benchmark Logger")
    parser.add_argument('--model', type=str, default="llama3.2-vision:11b", help="Nombre del modelo")
    parser.add_argument('--trial', type=int, default=1, help="Número de prueba")
    parsed_args, unknown = parser.parse_known_args()
    
    # Asegurar directorio aislado para la prueba
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.abspath(os.path.join(script_dir, '..'))
    safe_model = parsed_args.model.replace(':', '_')
    results_dir = os.path.join(project_root, 'results', f'{safe_model}_trial_{parsed_args.trial}')
    os.makedirs(results_dir, exist_ok=True)
    out_csv = os.path.join(results_dir, 'mission_summary.csv')

    rclpy.init(args=args)
    node = MissionBenchmarkNode(parsed_args.model, parsed_args.trial, out_csv)
    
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
