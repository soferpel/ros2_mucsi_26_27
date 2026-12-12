"""Launch para calibrar la cámara con el paquete camera_calibration."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NOMBRE_CAMARA: str = "usb_cam"
TOPIC_IMAGEN: str = f"/{NOMBRE_CAMARA}/image_raw"
PATRON_POR_DEFECTO: str = "8x6"
TAMANO_CUADRO_POR_DEFECTO: str = "0.025"


def _crear_nodo_calibrador(patron: LaunchConfiguration, tamano_cuadro: LaunchConfiguration) -> Node:
    """Crea el nodo de calibración de camera_calibration."""
    return Node(
        package="camera_calibration",
        executable="cameracalibrator",
        name="calibrador_camara",
        output="screen",
        # --no-service-check evita que el calibrador se quede bloqueado esperando
        # el servicio set_camera_info; la calibración se guarda con SAVE.
        arguments=["--size", patron, "--square", tamano_cuadro, "--no-service-check"],
        parameters=[{"camera": f"/{NOMBRE_CAMARA}"}],
        remappings=[("image", TOPIC_IMAGEN)],
    )


def generate_launch_description() -> LaunchDescription:
    """Genera la descripción de lanzamiento de la calibración."""
    patron = LaunchConfiguration("patron")
    tamano_cuadro = LaunchConfiguration("tamano_cuadro")
    return LaunchDescription(
        [
            DeclareLaunchArgument("patron", default_value=PATRON_POR_DEFECTO),
            DeclareLaunchArgument("tamano_cuadro", default_value=TAMANO_CUADRO_POR_DEFECTO),
            _crear_nodo_calibrador(patron, tamano_cuadro),
        ]
    )