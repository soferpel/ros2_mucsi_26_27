"""Corrección de la distorsión de la cámara con la calibración de usb_cam"""

from dataclasses import dataclass

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from numpy.typing import NDArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

TOPIC_IMAGEN_ENTRADA: str = '/usb_cam/image_raw'
TOPIC_INFO_CAMARA: str = '/usb_cam/camera_info'
TOPIC_IMAGEN_CORREGIDA: str = '/usb_cam/image_undistorted'
CODIFICACION_OPENCV: str = 'bgr8'
FILAS_MATRIZ_CAMARA: int = 3
COLUMNAS_MATRIZ_CAMARA: int = 3
# Con alpha = 0 se recorta la imagen para eliminar los bordes negros que deja la corrección
FACTOR_ALPHA: float = 0.0
# Evita saturar el log mientras falta la calibración o el tamaño no coincide
SEGUNDOS_ENTRE_AVISOS: float = 5.0


@dataclass(frozen=True)
class MapasCorreccion:
    """Tablas de remapeo que corrigen la distorsión para una resolución"""

    ancho: int
    alto: int
    mapa_x: NDArray[np.float32]
    mapa_y: NDArray[np.float32]


class NodoCorreccionDistorsion(Node):
    """Publica la imagen de la cámara con la distorsión de la lente corregida"""

    def __init__(self) -> None:
        """Crea el publicador y los suscriptores de imagen y calibración"""
        super().__init__('nodo_correccion_distorsion')
        self.bridge: CvBridge = CvBridge()
        self.mapas: MapasCorreccion | None = None

        # usb_cam publica con QoS de sensores (best effort), con el mismo perfil el suscriptor recibe mensajes tanto si el emisor es fiable como si no
        self.publicador = self.create_publisher(
            Image,
            TOPIC_IMAGEN_CORREGIDA,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            TOPIC_INFO_CAMARA,
            self._callback_info_camara,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            TOPIC_IMAGEN_ENTRADA,
            self._callback_imagen,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Corrigiendo {TOPIC_IMAGEN_ENTRADA}; el resultado se publica en '
            f'{TOPIC_IMAGEN_CORREGIDA}.'
        )

    def _callback_info_camara(self, info: CameraInfo) -> None:
        """Calcula los mapas de corrección con la primera calibración válida."""
        # La calibración no cambia durante la ejecución, basta con usar la primera, y evita recalcular los mapas con cada mensaje de camera_info
        if self.mapas is not None:
            return

        matriz_camara: NDArray[np.float64] = np.array(
            info.k,
            dtype=np.float64,
        ).reshape(FILAS_MATRIZ_CAMARA, COLUMNAS_MATRIZ_CAMARA)
        coeficientes: NDArray[np.float64] = np.array(info.d, dtype=np.float64)

        # Si usb_cam no encuentra el archivo de calibración, publica la matriz a ceros y sin coeficientes, con esos datos no se puede corregir nada
        if not matriz_camara.any() or coeficientes.size == 0:
            self.get_logger().warning(
                'La cámara no tiene calibración cargada, se espera una válida',
                throttle_duration_sec=SEGUNDOS_ENTRE_AVISOS,
            )
            return

        tamano: tuple[int, int] = (info.width, info.height)
        nueva_matriz, _ = cv2.getOptimalNewCameraMatrix(
            matriz_camara,
            coeficientes,
            tamano,
            FACTOR_ALPHA,
            tamano,
        )
        mapa_x, mapa_y = cv2.initUndistortRectifyMap(
            matriz_camara,
            coeficientes,
            None,
            nueva_matriz,
            tamano,
            cv2.CV_32FC1,
        )
        self.mapas = MapasCorreccion(info.width, info.height, mapa_x, mapa_y)
        self.get_logger().info(
            f'Calibración cargada para imágenes de {info.width}x{info.height}'
        )

    def _callback_imagen(self, mensaje: Image) -> None:
        """Corrige la distorsión de una imagen recibida y la vuelve a publicar"""
        if self.mapas is None:
            return

        if (mensaje.width, mensaje.height) != (self.mapas.ancho, self.mapas.alto):
            self.get_logger().warning(
                'La resolución de la imagen no coincide con la de la calibración, se descarta la imagen',
                throttle_duration_sec=SEGUNDOS_ENTRE_AVISOS,
            )
            return

        try:
            imagen: NDArray[np.uint8] = self.bridge.imgmsg_to_cv2(
                mensaje,
                desired_encoding=CODIFICACION_OPENCV,
            )
            imagen_corregida: NDArray[np.uint8] = cv2.remap(
                imagen,
                self.mapas.mapa_x,
                self.mapas.mapa_y,
                cv2.INTER_LINEAR,
            )
            # Se conserva la cabecera original para mantener la marca de tiempo
            mensaje_corregido: Image = self.bridge.cv2_to_imgmsg(
                imagen_corregida,
                encoding=CODIFICACION_OPENCV,
                header=mensaje.header,
            )
        except CvBridgeError as error:
            self.get_logger().error(
                f'No se pudo convertir la imagen con cv_bridge: {error}'
            )
            return

        self.publicador.publish(mensaje_corregido)


def main() -> None:
    """Ejecuta el nodo de corrección hasta que el usuario lo detenga"""
    rclpy.init()
    nodo = NodoCorreccionDistorsion()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        nodo.get_logger().info('Corrección interrumpida por el usuario')
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()