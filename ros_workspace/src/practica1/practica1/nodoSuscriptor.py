#!/usr/bin/python3
import csv
import json
import math
from pathlib import Path
from typing import TextIO, TypedDict

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from practica1_interfaces.msg import JointKinematics


NOMBRE_NODO: str = "suscriptor_articulaciones"
TOPIC_ARTICULACIONES: str = "/joint_states"
TOPIC_ESTADO_TRAYECTORIA: str = "/practica1/trajectory_status"
TOPIC_CINEMATICA: str = "/practica1/joint_kinematics"
TAMAÑO_COLA: int = 10
PROFUNDIDAD_COLA_ESTADO: int = 1
PERIODO_LOG_S: float = 1.0  # Cada cuántos segundos se muestra una lectura por pantalla
NANOSEGUNDOS_POR_SEGUNDO: int = 1_000_000_000
DECIMALES_LOG: int = 3  # Decimales que se muestran por pantalla
IDENTIFICADOR_SIN_IDENTIFICAR: str = "sin_identificar"
ARTICULACIONES_ROBOT: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
UMBRAL_MOVIMIENTO_RAD: float = 0.001
UMBRAL_VELOCIDAD_RAD_S: float = 0.01
CAMPO_CSV: tuple[str, ...] = (
    "run",
    "trayectoria",
    "time_s",
    "joint_name",
    "posicion",
    "velocidad",
    "aceleracion",
)


class MuestraArticulacion(TypedDict):
    """Estructura de una muestra de cinemática almacenada por el nodo."""

    tiempo: float
    run_id: str
    trajectory_id: str
    motion_type: str
    posiciones: dict[str, float]
    velocidades: dict[str, float | None]
    aceleraciones: dict[str, float | None]


class SuscriptorArticulaciones(Node):
    """Lee el estado de las articulaciones y guarda sus muestras."""

    def __init__(self) -> None:
        """Crea la suscripción a /joint_states y prepara el resto del nodo."""
        super().__init__(NOMBRE_NODO)
        # Muestras guardadas: cada una es un diccionario con el tiempo y los
        # valores de las articulaciones (posiciones, velocidades y aceleraciones)
        self.lista_articulaciones: list[MuestraArticulacion] = []
        ruta_predeterminada: Path = (
            Path.home()
            / "ros_workspace"
            / "src"
            / "practica1"
            / "data"
            / "joint_states.csv"
        )

        self._publicador_cinematica = self.create_publisher(
            JointKinematics, TOPIC_CINEMATICA, TAMAÑO_COLA
        )

        self.declare_parameter("output_csv", str(ruta_predeterminada))
        self._ruta_csv = Path(str(self.get_parameter("output_csv").value))
        self._ruta_csv.parent.mkdir(parents=True, exist_ok=True)
        archivo_nuevo: bool = (
            not self._ruta_csv.exists()
            or self._ruta_csv.stat().st_size == 0
        )
        self._archivo_csv: TextIO = self._ruta_csv.open(
            mode="a",
            newline="",
            encoding="utf-8",
        )
        self._escritor_csv = csv.DictWriter(
            self._archivo_csv,
            fieldnames=CAMPO_CSV,
        )
        if archivo_nuevo:
            self._escritor_csv.writeheader()
            self._archivo_csv.flush()

        self._estado_anterior: dict[str, tuple[float, float | None]] = {}
        self._ultimo_tiempo_ns: int | None = None
        self._en_movimiento: bool = False
        self._trayectoria_activa: bool = False
        self._run_id: str = ""
        self._trajectory_id: str = IDENTIFICADOR_SIN_IDENTIFICAR
        self._motion_type: str = IDENTIFICADOR_SIN_IDENTIFICAR
        self._filas_guardadas: int = 0

        # Con cada mensaje que llega a /joint_states se ejecuta self._callback
        self.create_subscription(
            JointState,
            TOPIC_ARTICULACIONES,
            self._callback,
            TAMAÑO_COLA,
        )
        self.create_subscription(
            String,
            TOPIC_ESTADO_TRAYECTORIA,
            self._procesar_estado_trayectoria,
            QoSProfile(
                depth=PROFUNDIDAD_COLA_ESTADO,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.get_logger().info(f"Escuchando en {TOPIC_ARTICULACIONES}...")

    def _reiniciar_referencia_temporal(self) -> None:
        """Evita calcular derivadas entre trayectorias distintas."""
        self._estado_anterior.clear()
        self._ultimo_tiempo_ns = None
        self._en_movimiento = False

    def _procesar_estado_trayectoria(self, mensaje: String) -> None:
        """Actualiza las etiquetas que publica el ejecutor de trayectorias."""
        try:
            estado = json.loads(mensaje.data)
        except json.JSONDecodeError as error:
            self.get_logger().warning(
                f"Se ignoró un estado de trayectoria no válido: {error}"
            )
            return

        if not isinstance(estado, dict) or not isinstance(
            estado.get("active"), bool
        ):
            self.get_logger().warning(
                "Se ignoró un estado de trayectoria con formato incompatible."
            )
            return

        if not estado["active"]:
            self._trayectoria_activa = False
            self._run_id = ""
            self._trajectory_id = IDENTIFICADOR_SIN_IDENTIFICAR
            self._motion_type = IDENTIFICADOR_SIN_IDENTIFICAR
            self._reiniciar_referencia_temporal()
            return

        campos_texto = ("run_id", "trajectory_id", "motion_type")
        identificadores_validos = all(
            isinstance(estado.get(campo), str)
            for campo in campos_texto
        )
        if not identificadores_validos:
            self.get_logger().warning(
                "Se ignoró un estado de trayectoria sin "
                "identificadores válidos."
            )
            return

        nueva_identidad = (
            estado["run_id"],
            estado["trajectory_id"],
            estado["motion_type"],
        )
        identidad_actual = (
            self._run_id,
            self._trajectory_id,
            self._motion_type,
        )
        if not self._trayectoria_activa or nueva_identidad != identidad_actual:
            self._reiniciar_referencia_temporal()
        self._run_id, self._trajectory_id, self._motion_type = nueva_identidad
        self._trayectoria_activa = True

    def _callback(self, mensaje: JointState) -> None:
        """Se ejecuta con cada mensaje de /joint_states.

        Solo procesa el mensaje si hay una trayectoria activa. Calcula el
        tiempo, las posiciones, las velocidades y las aceleraciones, y guarda
        la muestra cuando el robot se está moviendo.

        Args:
            mensaje: Nombres, posiciones y velocidades de las articulaciones.
        """
        if not self._trayectoria_activa:
            return
        if len(mensaje.name) != len(mensaje.position):
            self.get_logger().warning(
                "La muestra tiene distinto número de nombres y posiciones."
            )
            return

        # El sello de tiempo viene partido en segundos y nanosegundos: se juntan
        # en un solo número entero (nanosegundos) para no perder precisión
        sello = mensaje.header.stamp
        tiempo_ns = sello.sec * NANOSEGUNDOS_POR_SEGUNDO + sello.nanosec
        # Si el mensaje no trae sello de tiempo, se usa el reloj del nodo
        if tiempo_ns == 0:
            tiempo_ns = self.get_clock().now().nanoseconds
        if (
            self._ultimo_tiempo_ns is not None
            and tiempo_ns <= self._ultimo_tiempo_ns
        ):
            self.get_logger().warning(
                "Se ignoró una muestra cuya marca de tiempo no avanza."
            )
            return

        indices: dict[str, int] = {
            nombre: indice
            for indice, nombre in enumerate(mensaje.name)
            if nombre in ARTICULACIONES_ROBOT
        }
        if len(indices) != len(ARTICULACIONES_ROBOT):
            if indices:
                self.get_logger().warning(
                    "Se recibió una muestra parcial de las articulaciones."
                )
            return

        posiciones: dict[str, float] = {
            nombre: float(mensaje.position[indice])
            for nombre, indice in indices.items()
        }
        if not all(math.isfinite(valor) for valor in posiciones.values()):
            self.get_logger().warning(
                "Se ignoró una muestra con posiciones no finitas."
            )
            return

        delta_t: float | None = None
        if self._ultimo_tiempo_ns is not None:
            delta_t = (
                tiempo_ns - self._ultimo_tiempo_ns
            ) / NANOSEGUNDOS_POR_SEGUNDO

        velocidades_publicadas_validas: bool = (
            len(mensaje.velocity) == len(mensaje.name)
        )
        velocidad_no_finita: bool = False
        velocidades: dict[str, float | None] = {}
        if velocidades_publicadas_validas:
            for nombre, indice in indices.items():
                velocidad = float(mensaje.velocity[indice])
                if not math.isfinite(velocidad):
                    velocidades_publicadas_validas = False
                    velocidad_no_finita = True
                    break
                velocidades[nombre] = velocidad

        if not velocidades_publicadas_validas:
            if velocidad_no_finita:
                self.get_logger().warning(
                    "Se estimará la velocidad tras recibir un valor no finito."
                )
            velocidades = {}
            for nombre, posicion in posiciones.items():
                estado_anterior = self._estado_anterior.get(nombre)
                if estado_anterior is None or delta_t is None:
                    velocidades[nombre] = None
                else:
                    velocidades[nombre] = (
                        posicion - estado_anterior[0]
                    ) / delta_t

        aceleraciones: dict[str, float | None] = {}
        for nombre, velocidad in velocidades.items():
            estado_anterior = self._estado_anterior.get(nombre)
            velocidad_anterior = (
                estado_anterior[1] if estado_anterior is not None else None
            )
            if (
                velocidad is None
                or velocidad_anterior is None
                or delta_t is None
            ):
                aceleraciones[nombre] = None
            else:
                aceleraciones[nombre] = (
                    velocidad - velocidad_anterior
                ) / delta_t

        movimiento_por_posicion = any(
            abs(posiciones[nombre] - self._estado_anterior[nombre][0])
            >= UMBRAL_MOVIMIENTO_RAD
            for nombre in posiciones
            if nombre in self._estado_anterior
        )
        movimiento_por_velocidad = any(
            velocidad is not None
            and abs(velocidad) >= UMBRAL_VELOCIDAD_RAD_S
            for velocidad in velocidades.values()
        )
        en_movimiento: bool = (
            movimiento_por_posicion or movimiento_por_velocidad
        )

        if en_movimiento and not self._en_movimiento:
            self.get_logger().info(
                "Movimiento detectado; comienza el registro de muestras."
            )
        elif self._en_movimiento and not en_movimiento:
            self.get_logger().info(
                "Movimiento detenido; se pausa el registro de muestras."
            )
        self._en_movimiento = en_movimiento

        if not en_movimiento:
            for nombre, posicion in posiciones.items():
                self._estado_anterior[nombre] = (
                    posicion,
                    velocidades[nombre],
                )
            self._ultimo_tiempo_ns = tiempo_ns
            return

        # Cada muestra guarda los valores por nombre de articulación (no por
        # posición en la lista) porque el orden de los nombres en el mensaje
        # no está garantizado
        muestra_articulacion: MuestraArticulacion = {
            "tiempo": tiempo_ns / NANOSEGUNDOS_POR_SEGUNDO,
            "run_id": self._run_id,
            "trajectory_id": self._trajectory_id,
            "motion_type": self._motion_type,
            "posiciones": posiciones,
            "velocidades": velocidades,
            "aceleraciones": aceleraciones,
        }
        self.lista_articulaciones.append(muestra_articulacion)

        self._publicar_cinematica(
            muestra_articulacion["tiempo"],
            posiciones,
            velocidades,
            aceleraciones,
        )

        for nombre in ARTICULACIONES_ROBOT:
            self._escritor_csv.writerow(
                {
                    "run": self._run_id,
                    "trayectoria": self._trajectory_id,
                    "time_s": muestra_articulacion["tiempo"],
                    "joint_name": nombre,
                    "posicion": posiciones[nombre],
                    "velocidad": velocidades[nombre],
                    "aceleracion": aceleraciones[nombre],
                }
            )

        self._archivo_csv.flush()
        self._filas_guardadas += len(ARTICULACIONES_ROBOT)

        # Tiempo relativo a la primera muestra y valores redondeados solo para
        # que el log sea legible; los datos guardados mantienen toda la precisión
        tiempo_relativo: float = (
            muestra_articulacion["tiempo"]
            - self.lista_articulaciones[0]["tiempo"]
        )
        posiciones_redondeadas: dict[str, float] = {
            nombre: round(valor, DECIMALES_LOG)
            for nombre, valor in posiciones.items()
        }
        self.get_logger().info(
            f"t={tiempo_relativo:.{DECIMALES_LOG}f}s // "
            f"posiciones: {posiciones_redondeadas}",
            throttle_duration_sec=PERIODO_LOG_S,
        )

        for nombre, posicion in posiciones.items():
            self._estado_anterior[nombre] = (posicion, velocidades[nombre])
        self._ultimo_tiempo_ns = tiempo_ns


    def _publicar_cinematica(
        self,
        tiempo_s: float,
        posiciones: dict[str, float],
        velocidades: dict[str, float | None],
        aceleraciones: dict[str, float | None],
    ) -> None:
        """Publica posición, velocidad y aceleración en un mensaje.

        Args:
            tiempo_s: Instante de la muestra, expresado en segundos.
            posiciones: Posición actual de cada articulación.
            velocidades: Velocidad actual, o ``None`` si aún no se conoce.
            aceleraciones: Aceleración actual, o ``None`` si aún no se conoce.
        """
        mensaje = JointKinematics()
        mensaje.time_s = tiempo_s
        mensaje.joint_names = list(ARTICULACIONES_ROBOT)
        mensaje.posicion = [posiciones[n] for n in ARTICULACIONES_ROBOT]
        mensaje.velocidad = [
            math.nan if velocidades[n] is None else velocidades[n]
            for n in ARTICULACIONES_ROBOT
        ]
        mensaje.aceleracion = [
            math.nan if aceleraciones[n] is None else aceleraciones[n]
            for n in ARTICULACIONES_ROBOT
        ]
        self._publicador_cinematica.publish(mensaje)

    def destroy_node(self) -> bool:
        """Cierra el archivo de salida y destruye el nodo."""
        if not self._archivo_csv.closed:
            self._archivo_csv.flush()
            self._archivo_csv.close()
            self.get_logger().info(
                f"Filas guardadas: {self._filas_guardadas}. "
                f"Archivo: {self._ruta_csv}"
            )
        return super().destroy_node()


def main() -> None:
    """Arranca el nodo y lo mantiene escuchando hasta pulsar Ctrl+C."""
    rclpy.init()
    nodo = SuscriptorArticulaciones()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.get_logger().info(
            f"Muestras recogidas: {len(nodo.lista_articulaciones)}"
        )
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()