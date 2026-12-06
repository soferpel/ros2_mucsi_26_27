"""Suscripción y almacenamiento de imágenes distintas de la cámara."""

from datetime import datetime
from pathlib import Path

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from numpy.typing import NDArray
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

CANTIDAD_IMAGENES: int = 10
TOPIC_IMAGEN_POR_DEFECTO: str = '/usb_cam/image_raw'
DIRECTORIO_SALIDA_POR_DEFECTO: str = 'imagenes'
PROFUNDIDAD_COLA: int = 10
ANCHO_FIRMA_IMAGEN: int = 32
ALTO_FIRMA_IMAGEN: int = 24
UMBRAL_DIFERENCIA_MEDIA: float = 5.0


def _firma_visual(imagen: NDArray[np.uint8]) -> NDArray[np.uint8]:
    """Crea una firma reducida en escala de grises."""
    # El tamaño fijo permite comparar distintas resoluciones.
    # La reducción requiere menos cálculos que usar todos los píxeles.
    imagen_reducida: NDArray[np.uint8] = cv2.resize(
        imagen,
        (ANCHO_FIRMA_IMAGEN, ALTO_FIRMA_IMAGEN),
        interpolation=cv2.INTER_AREA,
    )
    return cv2.cvtColor(imagen_reducida, cv2.COLOR_BGR2GRAY)


def _imagen_repetida(
    firma_imagen: NDArray[np.uint8],
    firmas_almacenadas: list[NDArray[np.uint8]],
) -> bool:
    """Indica si la firma se parece visualmente a alguna ya almacenada."""
    return any(
        float(cv2.absdiff(firma_imagen, firma_almacenada).mean())
        < UMBRAL_DIFERENCIA_MEDIA
        for firma_almacenada in firmas_almacenadas
    )


class NodoIngesta(Node):
    """Guarda diez imágenes únicas recibidas por un topic de ROS 2."""

    def __init__(self) -> None:
        """Inicializa el suscriptor y prepara el directorio de salida."""
        super().__init__('nodo_ingesta')
        self.declare_parameter('topic_imagen', TOPIC_IMAGEN_POR_DEFECTO)
        self.declare_parameter(
            'directorio_salida',
            DIRECTORIO_SALIDA_POR_DEFECTO,
        )

        topic_imagen: str = str(self.get_parameter('topic_imagen').value)
        directorio: str = str(self.get_parameter('directorio_salida').value)
        self.directorio_salida: Path = Path(directorio).expanduser()
        self.directorio_salida.mkdir(parents=True, exist_ok=True)

        self.bridge: CvBridge = CvBridge()
        self.firmas_almacenadas: list[NDArray[np.uint8]] = []
        self.cantidad_almacenada: int = 0
        self.prefijo_archivo: str = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.create_subscription(
            Image,
            topic_imagen,
            self._callback_imagen,
            PROFUNDIDAD_COLA,
        )
        self.get_logger().info(
            f'Escuchando {topic_imagen}; se guardarán {CANTIDAD_IMAGENES} '
            f'imágenes distintas en {self.directorio_salida.resolve()}.'
        )

    @property
    def ingesta_completa(self) -> bool:
        """Indica si ya se almacenaron las diez imágenes requeridas."""
        return self.cantidad_almacenada >= CANTIDAD_IMAGENES

    def _callback_imagen(self, mensaje: Image) -> None:
        """Procesa el mensaje y guarda la imagen si no es repetida."""
        if self.ingesta_completa:
            return

        try:
            imagen: NDArray[np.uint8] = self.bridge.imgmsg_to_cv2(
                mensaje,
                desired_encoding='bgr8',
            )
        except CvBridgeError as error:
            self.get_logger().error(
                f'No se pudo convertir la imagen recibida: {error}'
            )
            return

        firma_imagen: NDArray[np.uint8] = _firma_visual(imagen)
        if _imagen_repetida(firma_imagen, self.firmas_almacenadas):
            self.get_logger().debug(
                'Imagen visualmente similar; se espera una imagen distinta.'
            )
            return

        numero_imagen: int = self.cantidad_almacenada + 1
        ruta_imagen: Path = self.directorio_salida / (
            f'{self.prefijo_archivo}_imagen_{numero_imagen:02d}.png'
        )
        try:
            imagen_guardada: bool = cv2.imwrite(str(ruta_imagen), imagen)
        except cv2.error as error:
            self.get_logger().error(
                f'No se pudo guardar {ruta_imagen}: {error}'
            )
            return

        if not imagen_guardada:
            self.get_logger().error(
                f'OpenCV no pudo guardar la imagen en {ruta_imagen}.'
            )
            return

        self.firmas_almacenadas.append(firma_imagen)
        self.cantidad_almacenada = numero_imagen
        self.get_logger().info(
            f'Imagen {self.cantidad_almacenada}/{CANTIDAD_IMAGENES} guardada: '
            f'{ruta_imagen}'
        )


def main() -> None:
    """Ejecuta el nodo hasta almacenar diez imágenes distintas."""
    rclpy.init()
    nodo = NodoIngesta()
    try:
        while rclpy.ok() and not nodo.ingesta_completa:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        nodo.get_logger().warning('Ingesta interrumpida por el usuario.')
    finally:
        cantidad_final: int = nodo.cantidad_almacenada
        nodo.destroy_node()
        rclpy.try_shutdown()

    if cantidad_final != CANTIDAD_IMAGENES:
        raise SystemExit(
            f'Ingesta incompleta: se guardaron {cantidad_final} '
            f'de {CANTIDAD_IMAGENES} imágenes distintas.'
        )


if __name__ == '__main__':
    main()
