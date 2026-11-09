#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


NOMBRE_NODO: str = "suscriptor_articulaciones"
TOPIC_ARTICULACIONES: str = "/joint_states"
TAMAÑO_COLA: int = 10
PERIODO_LOG_S: float = 1.0
NANOSEGUNDOS_POR_SEGUNDO: float = 1e9
DECIMALES_LOG = 3 

class SuscriptorArticulaciones(Node):
 
    def __init__(self):
        super().__init__(NOMBRE_NODO)
        self.lista_articulaciones = []
        self.create_subscription(JointState, TOPIC_ARTICULACIONES, self._callback, TAMAÑO_COLA)
        self.get_logger().info(f"Escuchando en {TOPIC_ARTICULACIONES}...")


    def _callback(self, mensaje: JointState) -> None:
        sello = mensaje.header.stamp
        tiempo = sello.sec + sello.nanosec / NANOSEGUNDOS_POR_SEGUNDO

        muestra_articulacion = {
            "tiempo": tiempo,
            "posiciones": dict(zip(mensaje.name, mensaje.position)),
            "velocidades": dict(zip(mensaje.name, mensaje.velocity)),
        }
        
        self.lista_articulaciones.append(muestra_articulacion)

        tiempo_relativo = muestra_articulacion["tiempo"] - self.lista_articulaciones[0]["tiempo"]
        posiciones_redondeadas = {
            nombre: round(valor, DECIMALES_LOG) for nombre, valor in muestra_articulacion["posiciones"].items()
        }
        self.get_logger().info(
            f"t={tiempo_relativo:.{DECIMALES_LOG}f}s // posiciones: {posiciones_redondeadas}",
            throttle_duration_sec=PERIODO_LOG_S,
        )
  
 
if __name__ == '__main__':
    rclpy.init()
    nodo = SuscriptorArticulaciones()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    nodo.get_logger().info(f"Muestras recogidas: {len(nodo.lista_articulaciones)}")
    nodo.destroy_node()
    rclpy.try_shutdown()
 