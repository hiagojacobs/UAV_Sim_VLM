#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rcl_interfaces.msg import Log
import csv
import json
import os
import argparse
import time
from datetime import datetime
import cv2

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
        
        # --- Paper Metrics ---
        self.vlm_qr_detections = 0
        self.cv_qr_detections = 0
        self.start_time = None 
        self.end_time = None
        self.bridge = None
        
        try:
            from cv_bridge import CvBridge
            import pyzbar.pyzbar as pyzbar
            self.bridge = CvBridge()
            self.pyzbar = pyzbar
            self.get_logger().info("CV Baseline enabled (pyzbar)")
        except ImportError:
            self.get_logger().warn("Could not load cv_bridge or pyzbar. CV baseline will be 0.")

        self.mission_state = "IDLE"
        self.is_finished = False

        # Subscriptions
        self.create_subscription(String, '/vlm/vlm/indoor/copilot', self.indoor_copilot_cb, 10)
        from sensor_msgs.msg import Image
        self.create_subscription(Image, '/camera/down/image_raw', self._cv_baseline_cb, 10)
        self.create_subscription(Log, '/rosout', self.rosout_cb, 100)
        self.create_subscription(String, '/vlm/mission_status', self.status_cb, 10)

        self.get_logger().info(f"--- Benchmark Started ---")
        self.get_logger().info(f"Model: {self.model_name} | Trial: {self.trial_num} | Mission: {self.mission_id}")
        
    def _cv_baseline_cb(self, msg):
        if self.bridge is None or self.mission_state in ['IDLE', 'LANDED']:
            return
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
            barcodes = self.pyzbar.decode(gray)
            if barcodes:
                self.cv_qr_detections += 1
        except Exception:
            pass

    def rosout_cb(self, msg: Log):
        if msg.name == "VlmIndoorAdvisor":
            if "VLM returned invalid JSON" in msg.msg:
                self.hallucinations_format += 1
                self.total_queries += 1
                
    def indoor_copilot_cb(self, msg: String):
        self.total_queries += 1
        try:
            data = json.loads(msg.data)
            if "vlm_latency" in data:
                self.latencies.append(data["vlm_latency"])
            
            if data.get("qr_visible") is True:
                self.vlm_qr_detections += 1
            
            expected_keys = {"line_visible", "qr_visible", "advice"}
            if not expected_keys.issubset(data.keys()):
                self.hallucinations_logic += 1
            else:
                self.correct_actions += 1
        except json.JSONDecodeError:
            pass

    def status_cb(self, msg: String):
        parts = msg.data.split('|')
        for part in parts:
            if part.startswith('STATE:'):
                new_state = part[6:]
                if self.mission_state != new_state:
                    self.get_logger().info(f"State: {self.mission_state} -> {new_state}")
                    if self.mission_state == "IDLE" and new_state != "IDLE":
                        self.start_time = time.time()
                    self.mission_state = new_state
                
                if new_state in ['LANDING', 'CENTERING_ON_H', 'RETURN_TO_H']:
                    if not self.mission_cleared:
                        self.end_time = time.time()
                        self.mission_cleared = True
                
                if new_state == 'IDLE' and self.start_time is not None and (time.time() - self.start_time > 10.0):
                    self.mission_cleared = True
                    if self.end_time is None: self.end_time = time.time()
                    self.save_and_exit()
                elif new_state in ['FAILSAFE', 'CRASHED', 'SAFETY_LAND']:
                    # Only abort if the drone actually started the mission. Preflight EKF errors are ignored.
                    if self.start_time is not None:
                        if self.end_time is None: self.end_time = time.time()
                        self.save_and_exit()

    def save_and_exit(self):
        if self.is_finished: return
        self.is_finished = True
        
        if self.end_time is None: self.end_time = time.time()
        
        avg_latency = sum(self.latencies) / len(self.latencies) if self.latencies else 0.0
        max_latency = max(self.latencies) if self.latencies else 0.0
        duration = self.end_time - self.start_time if (self.start_time and self.end_time) else 0.0
        out_folder = os.path.dirname(self.output_csv)

        print(f"[Benchmark] Finalizing benchmark. Saving to {out_folder}...")
        
        # 1. Save Local CSV
        try:
            file_exists = os.path.isfile(self.output_csv)
            with open(self.output_csv, mode='a', newline='') as f:
                writer = csv.writer(f)
                if not file_exists:
                    writer.writerow(['timestamp', 'model', 'trial_idx', 'mission_id', 'total_queries', 'correct_actions', 'hallucinations_format', 'hallucinations_logic', 'vlm_qr_detections', 'cv_qr_detections', 'duration_s', 'avg_latency', 'max_latency', 'mission_cleared'])
                writer.writerow([datetime.now().strftime("%Y-%m-%d %H:%M:%S"), self.model_name, self.trial_num, self.mission_id, self.total_queries, self.correct_actions, self.hallucinations_format, self.hallucinations_logic, self.vlm_qr_detections, self.cv_qr_detections, round(duration, 2), round(avg_latency, 3), round(max_latency, 3), self.mission_cleared])
        except Exception as e:
            print(f"[Benchmark] Error saving local CSV: {e}")

        # 2. Get Flight Metrics (mean/max error)
        mean_err, max_err = 0.0, 0.0
        try:
            import subprocess
            plot_script = os.path.expanduser('~/VLM_UAV_Sim/ros2_ws/src/uav_simulator/scripts/plot_flight_data.py')
            if os.path.exists(plot_script):
                subprocess.run(['python3', plot_script, '--out', out_folder, '--flat'], check=True, timeout=10)
                metrics_file = os.path.join(out_folder, "tracking_error_metrics.json")
                if os.path.exists(metrics_file):
                    with open(metrics_file, "r") as mf:
                        metrics = json.load(mf)
                    mean_err = metrics.get("mean_error", 0.0)
                    max_err  = metrics.get("max_error",  0.0)
        except Exception as e:
            print(f"[Benchmark] Flight plot error: {e}")

        # 3. Update Master CSV
        try:
            results_root = os.path.dirname(os.path.dirname(out_folder))
            global_csv = os.path.join(results_root, 'GLOBAL_BENCHMARK_MASTER.csv')
            global_exists = os.path.isfile(global_csv)
            with open(global_csv, mode='a', newline='') as gf:
                gwriter = csv.writer(gf)
                if not global_exists:
                    gwriter.writerow(['timestamp', 'model', 'mission', 'trial', 'queries', 'correct', 'logic_err', 'format_err', 'latency_avg_s', 'latency_max_s', 'track_error_mean_m', 'track_error_max_m', 'cleared', 'vlm_qr_detections', 'cv_qr_detections', 'duration_s'])
                gwriter.writerow([datetime.now().strftime("%Y-%m-%d %H:%M:%S"), self.model_name, self.mission_id, self.trial_num, self.total_queries, self.correct_actions, self.hallucinations_logic, self.hallucinations_format, round(avg_latency, 3), round(max_latency, 3), round(mean_err, 3), round(max_err, 3), self.mission_cleared, self.vlm_qr_detections, self.cv_qr_detections, round(duration, 2)])
        except Exception as e:
            print(f"[Benchmark] Error updating Master CSV: {e}")

        # 4. Generate Charts (Headless)
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            
            # Comparison Chart
            labels = ['VLM QR', 'CV QR', 'Logic Err']
            vals = [self.vlm_qr_detections, self.cv_qr_detections, self.hallucinations_logic]
            plt.figure(figsize=(6,4))
            plt.bar(labels, vals, color=['#1f77b4', '#9467bd', '#ff7f0e'])
            plt.title(f"Comparison: {self.model_name} | Cleared: {self.mission_cleared}")
            plt.savefig(os.path.join(out_folder, 'performance_comparison_chart.png'))
            plt.close()
            
            # Latency vs Error Chart
            fig, ax1 = plt.subplots(figsize=(8, 5))
            ax1.bar([0, 1], [avg_latency, max_latency], width=0.35, color='#4C72B0', label='Latency (s)')
            ax1.set_ylabel('Latency (s)', color='#4C72B0')
            ax2 = ax1.twinx()
            ax2.bar([0.35, 1.35], [mean_err, max_err], width=0.35, color='#55A868', alpha=0.8, label='Error (m)')
            ax2.set_ylabel('Tracking Error (m)', color='#55A868')
            plt.title(f"Latency vs Error: {self.model_name}")
            plt.savefig(os.path.join(out_folder, 'latency_vs_error_chart.png'))
            plt.close()
        except Exception as e:
            print(f"[Benchmark] Plotting error: {e}")

        print("[Benchmark] Benchmark results saved successfully. Stopping trial now...")
        import signal
        os.kill(os.getpid(), signal.SIGINT)

def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', type=str, default="llama3.2-vision:11b")
    parser.add_argument('--trial', type=int, default=1)
    parser.add_argument('--mission', type=str, default="all")
    parsed_args, unknown = parser.parse_known_args()
    
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.abspath(os.path.join(script_dir, '..'))
    safe_model = parsed_args.model.replace(':', '_')
    results_dir = os.path.join(project_root, 'results', 'paper2_notebook', f"mission{parsed_args.mission}", f"{safe_model}_trial{parsed_args.trial}")
    os.makedirs(results_dir, exist_ok=True)
    out_csv = os.path.join(results_dir, 'mission_summary.csv')

    rclpy.init(args=args)
    node = MissionBenchmarkNode(parsed_args.model, parsed_args.trial, parsed_args.mission, out_csv)
    
    import signal
    def handle_sigterm(signum, frame):
        node.get_logger().info("SIGTERM received. Triggering graceful exit...")
        raise SystemExit()
    signal.signal(signal.SIGTERM, handle_sigterm)

    try:
        rclpy.spin(node)
    except BaseException as e:
        print(f"[Benchmark] Shutting down benchmark node (Reason: {type(e).__name__})...")
    finally:
        # Asegurar guardado ANTES de destruir el nodo
        node.save_and_exit()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass

if __name__ == '__main__':
    main()
