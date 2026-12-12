"""Launch del publicador de imágenes de la cámara con el paquete usb_cam."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NOMBRE_PAQUETE: str = "practica2"
NOMBRE_CAMARA: str = "usb_cam"
DISPOSITIVO_POR_DEFECTO: str = "/dev/video0"
ANCHO_IMAGEN: int = 640
ALTO_IMAGEN: int = 480
FORMATO_PIXEL_POR_DEFECTO: str = "mjpeg2rgb"
FOTOGRAMAS_POR_SEGUNDO_POR_DEFECTO: str = "15.0"
METODO_LECTURA: str = "mmap"
CARPETA_CONFIG: str = "config"
ARCHIVO_CALIBRACION: str = "calibracion_camara.yaml"
PREFIJO_URL_ARCHIVO: str = "file://"
TOPIC_IMAGEN: str = f"/{NOMBRE_CAMARA}/image_raw"
TOPIC_INFO_CAMARA: str = f"/{NOMBRE_CAMARA}/camera_info"
SERVICIO_INFO_CAMARA: str = f"/{NOMBRE_CAMARA}/set_camera_info"


def _crear_nodo_camara(
    dispositivo: LaunchConfiguration,
    formato_pixel: LaunchConfiguration,
    fotogramas_por_segundo: LaunchConfiguration,
) -> Node:
    """Crea el nodo de usb_cam que publica las imágenes de la cámara."""
    ruta_calibracion = PathJoinSubstitution(
        [FindPackageShare(NOMBRE_PAQUETE), CARPETA_CONFIG, ARCHIVO_CALIBRACION]
    )
    return Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name=NOMBRE_CAMARA,
        output="screen",
        parameters=[
            {
                "video_device": dispositivo,
                "image_width": ANCHO_IMAGEN,
                "image_height": ALTO_IMAGEN,
                "pixel_format": formato_pixel,
                # Los argumentos de launch llegan como texto; usb_cam espera un float.
                "framerate": ParameterValue(fotogramas_por_segundo, value_type=float),
                "io_method": METODO_LECTURA,
                "camera_name": NOMBRE_CAMARA,
                "camera_frame_id": NOMBRE_CAMARA,
                # Carga la calibración del paquete para publicarla en camera_info.
                "camera_info_url": [PREFIJO_URL_ARCHIVO, ruta_calibracion],
            }
        ],
        remappings=[
            ("image_raw", TOPIC_IMAGEN),
            ("camera_info", TOPIC_INFO_CAMARA),
            ("set_camera_info", SERVICIO_INFO_CAMARA),
        ],
    )


def _crear_visor_imagen() -> Node:
    """Crea el visor rqt_image_view que muestra las imágenes de la cámara."""
    return Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="visor_imagen",
        output="screen",
        arguments=[TOPIC_IMAGEN],
    )


def generate_launch_description() -> LaunchDescription:
    """Genera la descripción de lanzamiento de la cámara y el visor."""
    dispositivo = LaunchConfiguration("dispositivo")
    formato_pixel = LaunchConfiguration("formato_pixel")
    fotogramas_por_segundo = LaunchConfiguration("fps")
    return LaunchDescription(
        [
            DeclareLaunchArgument("dispositivo", default_value=DISPOSITIVO_POR_DEFECTO),
            DeclareLaunchArgument("formato_pixel", default_value=FORMATO_PIXEL_POR_DEFECTO),
            DeclareLaunchArgument("fps", default_value=FOTOGRAMAS_POR_SEGUNDO_POR_DEFECTO),
            _crear_nodo_camara(dispositivo, formato_pixel, fotogramas_por_segundo),
            _crear_visor_imagen(),
        ]
    )