#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math
import tf_transformations
from rclpy.signals import SignalHandlerOptions

class ControlCirculoReal(Node):
    def __init__(self):
        super().__init__('control_circulo')
        
        # Suscriptores y Publicadores
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        qos_scan = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan_filtered', self.scan_callback, qos_scan)
        
        # Variables de APF (Evasión)
        self.repulsion_x = 0.0
        self.repulsion_y = 0.0
        self.min_dist_frontal = 1.0
        self.obstaculo_cerca = False
        self.umbral_frontal = 0.35
        self.umbral_lateral = 0.25
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.error_pub = self.create_publisher(Point, '/tracking_error', 10)
        self.path_pub = self.create_publisher(Point, '/desired_trajectory', 10)
        self.actual_pub = self.create_publisher(Point, '/actual_trajectory', 10)
        
        # Parámetros Kelly & Diaz (Modificado a PID)
        self.h = 0.15      # Distancia del punto de control
        self.k_p = 1.5     # Ganancia proporcional
        self.k_i = 0.01    # Ganancia integral
        self.k_d = 0.1     # Ganancia derivativa
        
        # Variables PID
        self.int_e_x = 0.0
        self.int_e_y = 0.0
        self.prev_e_x = 0.0
        self.prev_e_y = 0.0
        self.last_log_time = self.get_clock().now()
        
        # --- LÓGICA DE RESET INTERNO ---
        self.offset_x = None
        self.offset_y = None
        self.offset_theta = None
        
        self.x = 0.0; self.y = 0.0; self.theta = 0.0
        
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(0.05, self.control_loop)
    
    def odom_callback(self, msg):
        # Obtener pose cruda del sensor [cite: 18]
        raw_x = msg.pose.pose.position.x
        raw_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        euler = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])
        raw_theta = euler[2]

        # Primer callback: establecer el origen local
        if self.offset_x is None:
            self.offset_x = raw_x
            self.offset_y = raw_y
            self.offset_theta = raw_theta
            self.get_logger().info(f"Circulo: Odometria reseteada a (0,0) local.")

        # Transformación de coordenadas relativas al inicio
        dx = raw_x - self.offset_x
        dy = raw_y - self.offset_y
        
        # Rotación para que el frente del robot al arrancar sea siempre el eje X+
        self.x = dx * math.cos(-self.offset_theta) - dy * math.sin(-self.offset_theta)
        self.y = dx * math.sin(-self.offset_theta) + dy * math.cos(-self.offset_theta)
        self.theta = raw_theta - self.offset_theta

    def scan_callback(self, msg):
        distancia_minima = 10.0
        
        for r in msg.ranges:
            if math.isinf(r) or math.isnan(r) or r < 0.01:
                continue
            distancia_minima = min(distancia_minima, r)
                
        self.min_dist_frontal = distancia_minima
        self.obstaculo_cerca = (distancia_minima < self.umbral_frontal)

        # LOG DE DIAGNÓSTICO
        now = self.get_clock().now()
        if (now - self.last_log_time).nanoseconds / 1e9 > 0.5:
            if not self.obstaculo_cerca:
                self.get_logger().info(f"LIDAR: Libre. Distancia: {distancia_minima:.2f}m")
            else:
                if distancia_minima < 0.22:
                    self.get_logger().error(f"LIDAR: COLISION! Distancia: {distancia_minima:.2f}m")
                else:
                    self.get_logger().warn(f"LIDAR: OBSTACULO! Distancia: {distancia_minima:.2f}m")
            self.last_log_time = now

    def control_loop(self):
        if self.offset_x is None: return

        t = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        
        # Trayectoria Deseada Circular
        R = 1.0; w_d = 0.15
        x_d = R * math.cos(w_d * t)
        y_d = R * math.sin(w_d * t)
        xd_dot = -R * w_d * math.sin(w_d * t)
        yd_dot = R * w_d * math.cos(w_d * t)
        
        # Punto de control desplazado (Kelly & Diaz) [cite: 54]
        x_c = self.x + self.h * math.cos(self.theta)
        y_c = self.y + self.h * math.sin(self.theta)
        
        # Errores de posición
        e_x = x_d - x_c
        e_y = y_d - y_c
        error_total = math.hypot(e_x, e_y)
        
        dt = 0.05
        # Integrales
        self.int_e_x += e_x * dt
        self.int_e_y += e_y * dt
        
        # Derivadas
        d_e_x = (e_x - self.prev_e_x) / dt
        d_e_y = (e_y - self.prev_e_y) / dt
        
        self.prev_e_x = e_x
        self.prev_e_y = e_y
        
        # Ley de control PID + Feedforward
        u_x = xd_dot + self.k_p * e_x + self.k_i * self.int_e_x + self.k_d * d_e_x
        u_y = yd_dot + self.k_p * e_y + self.k_i * self.int_e_y + self.k_d * d_e_y
        
        # Matriz inversa para robot diferencial [cite: 82]
        v = u_x * math.cos(self.theta) + u_y * math.sin(self.theta)
        w = (-u_x * math.sin(self.theta) + u_y * math.cos(self.theta)) / self.h
        
        cmd = Twist()
        cmd.linear.x = max(min(float(v), 0.5), -0.5)
        cmd.angular.z = max(min(float(w), 1.5), -1.5)
        self.cmd_pub.publish(cmd)
        
        # Publicar para rqt_plot en tiempo real
        self.error_pub.publish(Point(x=e_x, y=e_y, z=error_total))
        self.path_pub.publish(Point(x=x_d, y=y_d, z=0.0))
        self.actual_pub.publish(Point(x=x_c, y=y_c, z=0.0))

def main(args=None):
    # Usar SignalHandlerOptions.NO para evitar el crash de contexto al dar Ctrl+C
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ControlCirculoReal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Deteniendo prueba circular...")
        node.cmd_pub.publish(Twist())
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()