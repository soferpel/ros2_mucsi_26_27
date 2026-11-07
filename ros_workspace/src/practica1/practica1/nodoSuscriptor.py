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
        self.listaArticulaciones = []
        self.create_subscription(JointState, TOPIC_ARTICULACIONES, self._callback, TAMAÑO_COLA)
        self.get_logger().info(f"Escuchando en {TOPIC_ARTICULACIONES}...")
 
    def _callback(self, mensaje: JointState):
        sello = mensaje.header.stamp
        return sello.sec + sello.nanosec/NANOSEGUNDOS_POR_SEGUNDO

        muestraArticulacion = {
            "tiempo": self._obtener_tiempo(mensaje),
            "posiciones": dict(zip(mensaje.name, mensaje.position)),
            "velocidades": dict(zip(mensaje.name, mensaje.velocity)),
        }
        self.listaArticulaciones.append(muestraArticulacion)

        tiempo_relativo = muestraArticulacion["tiempo"] - self.listaArticulaciones[0]["tiempo"]
        posiciones_redondeadas = {
            nombre: round(valor, DECIMALES_LOG) for nombre, valor in muestraArticulacion["posiciones"].items()
        }

        self.get_logger().info(
            f"t={tiempo_relativo:.3f}s // posiciones: {posiciones_redondeadas}",
            throttle_duration_sec=PERIODO_LOG_S,
        )
  
 
if __name__ == '__main__':
    rclpy.init()
    nodo = SuscriptorArticulaciones()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    nodo.get_logger().info(f"Muestras recogidas: {len(nodo.listaArticulaciones)}")
    nodo.destroy_node()
    rclpy.try_shutdown()
 