#!/usr/bin/env python3
import time
import json
import os
import sys
import csv
from datetime import datetime

# Añadir el path para importar vlm_client
sys.path.append(os.path.abspath("ros2_ws/src/vlm_copilot"))
from vlm_copilot.vlm_client import encode_image, call_ollama_streaming

OLLAMA_URL = "http://localhost:11434"
DEFAULT_MODEL = "llama3.2-vision:11b"
PROMPT = "You are a UAV copilot for the VLM Air Mission. Analyze the image and provide a JSON response with: 'action' (turn_left, turn_right, straight, land), 'yaw_correction' (float in degrees), and 'reasoning' (short explanation)."

def run_latency_test(image_path, model_name=DEFAULT_MODEL):
    print(f"\n--- Probando Latencia con {model_name} ---")
    
    if not os.path.exists(image_path):
        print(f"ERROR: No se encontró la imagen {image_path}")
        return None

    import cv2
    frame = cv2.imread(image_path)
    img_b64 = encode_image(frame)

    # Tiempos críticos
    start_time = time.perf_counter()
    t1_first_token = None
    t2_action_ready = None
    
    def on_partial(fields, new_keys):
        nonlocal t1_first_token, t2_action_ready
        now = time.perf_counter() - start_time
        
        if not t1_first_token:
            t1_first_token = now
            print(f"  [T1] Primer token recibido: {t1_first_token:.3f}s")
            
        if 'action' in new_keys and not t2_action_ready:
            t2_action_ready = now
            print(f"  [T2] Acción '{fields['action']}' detectada: {t2_action_ready:.3f}s")

    try:
        full_resp = call_ollama_streaming(
            url=OLLAMA_URL,
            model=model_name,
            prompt=PROMPT,
            image_b64=img_b64,
            timeout=30.0,
            on_partial=on_partial
        )
        t3_total = time.perf_counter() - start_time
        print(f"  [T3] Respuesta completa finalizada: {t3_total:.3f}s")
        
        return {
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "model": model_name,
            "t1_first_token": t1_first_token,
            "t2_action_ready": t2_action_ready,
            "t3_total": t3_total,
            "action": full_resp.get("action", "unknown")
        }
    except Exception as e:
        print(f"ERROR en la inferencia: {e}")
        return None

def save_to_csv(data, filename="/home/hiago/UAV_Sim_VLM/VLM/results/paper2_notebook/latency_benchmark.csv"):
    file_exists = os.path.isfile(filename)
    with open(filename, mode='a', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=data.keys())
        if not file_exists:
            writer.writeheader()
        writer.writerow(data)

if __name__ == "__main__":
    # Si no hay imagen, el script fallará, avisando al usuario.
    # Por ahora, buscamos un frame de prueba en el dataset de la VLM.
    test_image = "VLM/dataset/vlm_test_frame.jpg"
    
    # Crear un frame vacío de prueba si no existe, solo para validar el script
    if not os.path.exists(test_image):
        import numpy as np
        import cv2
        dummy = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(dummy, "VLM Mission Simulation", (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        cv2.imwrite(test_image, dummy)
        print(f"INFO: Se creó una imagen de prueba temporal en {test_image}")

    result = run_latency_test(test_image)
    if result:
        save_to_csv(result)
        print(f"\nResultado guardado en VLM/results/latency_benchmark.csv")
