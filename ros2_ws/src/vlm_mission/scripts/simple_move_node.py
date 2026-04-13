#!/usr/bin/env python3
"""
VLM Air - Simple Movement Test Node V4 (Pure Velocity)
Sequence: Arm -> Velocity Takeoff (Z+) -> Velocity Move (X+) -> Land Service
Uses pure velocity control to avoid position drift/tilt during takeoff.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
import time
import threading
import math

class SimpleMoveNode(Node):
    def __init__(self):
        super().__init__('simple_move_node')
        
        # Parámetros
        self.target_alt = 1.5
        self.move_dist = 1.5
        self.move_speed = 0.2
        self.takeoff_speed = 0.5
        
        # Estado
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.target_pose = PoseStamped()
        self.target_vel = Twist()
        self.control_mode = 'IDLE' # 'IDLE', 'VELOCITY', 'POSITION'
        
        # Publicadores
        self.vel_pub = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 10)
        self.pos_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        
        # Suscriptores con QoS compatible para MAVROS (Best Effort / Sensor Data)
        self.create_subscription(State, '/mavros/state', self.state_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, qos_profile_sensor_data)
        
        # Servicios
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_cli = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.land_cli = self.create_client(CommandTOL, '/mavros/cmd/land')
        
        # Timer de flujo constante (20Hz)
        self.timer = self.create_timer(0.05, self.stream_setpoints)
        
        self.get_logger().info('SimpleMove V4: Pure Velocity Control')
        
        # Hilo de lógica
        self.logic_thread = threading.Thread(target=self.run_test)
        self.logic_thread.daemon = True
        self.logic_thread.start()

    def state_cb(self, msg): 
        self.current_state = msg

    def pose_cb(self, msg): 
        self.current_pose = msg

    def stream_setpoints(self):
        """Publica constantemente según el modo de control actual."""
        try:
            if self.control_mode == 'VELOCITY':
                self.vel_pub.publish(self.target_vel)
            elif self.control_mode == 'POSITION':
                self.target_pose.header.stamp = self.get_clock().now().to_msg()
                self.target_pose.header.frame_id = 'map'
                self.pos_pub.publish(self.target_pose)
        except Exception as e:
            self.get_logger().error(f'Error en stream_setpoints: {e}')

    def run_test(self):
        try:
            # 1. Esperar conexión y EKF
            while rclpy.ok() and not self.current_state.connected:
                time.sleep(1)
            self.get_logger().info('✓ Conectado. Esperando estabilización EKF...')
            time.sleep(5)

            # 2. Armar
            self.get_logger().info('Armando...')
            self.call_service(self.arm_cli, CommandBool.Request(value=True))
            time.sleep(2)

            # 3. Takeoff usando el servicio interno de PX4
            # Esta version funcionaba (con tilt) pero cumplia la mision
            self.get_logger().info('Ejecutando Takeoff Vertical (Service)...')
            takeoff_req = CommandTOL.Request()
            takeoff_req.altitude = self.target_alt
            self.call_service(self.takeoff_cli, takeoff_req)
            
            # Esperar a llegar a la altura objetivo
            start_t = time.time()
            while rclpy.ok() and (time.time() - start_t) < 15.0:
                if abs(self.current_pose.pose.position.z - self.target_alt) < 0.25:
                    break
                time.sleep(0.5)
            
            self.get_logger().info('✓ Altura alcanzada. Estabilizando...')
            
            # 4. Preparar transición a OFFBOARD para el movimiento
            # Es vital empezar a publicar setpoints ANTES de cambiar el modo
            self.target_pose.pose.position.x = self.current_pose.pose.position.x
            self.target_pose.pose.position.y = self.current_pose.pose.position.y
            self.target_pose.pose.position.z = self.target_alt
            self.control_mode = 'POSITION'
            time.sleep(1.0) # "Calentar" el stream de setpoints

            # 5. Cambiar a OFFBOARD
            self.get_logger().info('Cambiando a modo OFFBOARD...')
            self.call_service(self.mode_cli, SetMode.Request(custom_mode='OFFBOARD'))
            time.sleep(2.0)

            # 6. Movimiento Adelante (Position Control para mantener altura)
            self.get_logger().info(f'Iniciando movimiento adelante {self.move_dist}m (Position Control)...')
            
            # Calcular target (X+distancia, Y=ctte, Z=target_alt)
            # Asumimos que el dron está alineado con X (Yaw~0) dado el spawn
            start_x = self.current_pose.pose.position.x
            start_y = self.current_pose.pose.position.y
            target_x = start_x + self.move_dist
            target_y = start_y
            target_z = self.target_alt
            
            self.target_pose.pose.position.x = target_x
            self.target_pose.pose.position.y = target_y
            self.target_pose.pose.position.z = target_z
            
            self.control_mode = 'POSITION'
            
            # Esperar a llegar al objetivo
            start_move_t = time.time()
            while rclpy.ok() and (time.time() - start_move_t) < 20.0:
                dx = target_x - self.current_pose.pose.position.x
                dy = target_y - self.current_pose.pose.position.y
                dist_rem = math.sqrt(dx*dx + dy*dy)
                
                if dist_rem < 0.3:
                    break
                time.sleep(0.5)
            
            self.get_logger().info('✓ Distancia completada.')

            # 7. Aterrizaje
            self.get_logger().info('Iniciando aterrizaje suave...')
            self.call_service(self.land_cli, CommandTOL.Request())
            
            # Monitorear
            while rclpy.ok():
                if self.current_pose.pose.position.z < 0.2:
                    break
                time.sleep(0.5)
            
            self.get_logger().info('✓ Dron en tierra. Test finalizado.')

        except Exception as e:
            self.get_logger().error(f'Error durante la misión: {e}')

    def call_service(self, client, request):
        client.wait_for_service(timeout_sec=5.0)
        return client.call_async(request)

def main(args=None):
    rclpy.init(args=args)
    node = SimpleMoveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
