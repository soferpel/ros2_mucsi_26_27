#!/usr/bin/python3
import csv
import json
import math
from pathlib import Path
from typing import TextIO

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


NOMBRE_NODO: str = "suscriptor_articulaciones"
TOPIC_ARTICULACIONES: str = "/joint_states"
TOPIC_ESTADO_TRAYECTORIA: str = "/practica1/trajectory_status"
TAMAÑO_COLA: int = 10
PERIODO_LOG_S: float = 1.0
NANOSEGUNDOS_POR_SEGUNDO: int = 1_000_000_000
DECIMALES_LOG: int = 3
UMBRAL_MOVIMIENTO_RAD: float = 0.001
UMBRAL_VELOCIDAD_RAD_S: float = 0.01
ARTICULACIONES_ROBOT: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
CAMPO_CSV: tuple[str, ...] = (
    "run_id",
    "trajectory_id",
    "motion_type",
    "stamp_sec",
    "stamp_nanosec",
    "joint_name",
    "position_rad",
    "velocity_rad_s",
    "acceleration_rad_s2",
)


class SuscriptorArticulaciones(Node):

    def __init__(self) -> None:
        super().__init__(NOMBRE_NODO)
        ruta_predeterminada = (
            Path.home() / "ros_workspace" / "data" / "joint_states.csv"
        )
        self.declare_parameter("output_csv", str(ruta_predeterminada))
        self._ruta_csv = Path(str(self.get_parameter("output_csv").value))
        self._ruta_csv.parent.mkdir(parents=True, exist_ok=True)
        archivo_nuevo = (
            not self._ruta_csv.exists() or self._ruta_csv.stat().st_size == 0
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

        self.lista_articulaciones: list[dict[str, object]] = []
        self._estado_anterior: dict[str, tuple[float, float | None]] = {}
        self._ultimo_tiempo_ns: int | None = None
        self._en_movimiento = False
        self._trayectoria_activa = False
        self._run_id = ""
        self._trajectory_id = "sin_identificar"
        self._motion_type = "sin_identificar"
        self._numero_trayectoria_automatica = 0
        self._filas_guardadas = 0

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
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.get_logger().info(
            f"Escuchando en {TOPIC_ARTICULACIONES}; "
            f"guardando datos en {self._ruta_csv}"
        )

    def _reiniciar_referencia_temporal(self) -> None:
        self._estado_anterior.clear()
        self._ultimo_tiempo_ns = None
        self._en_movimiento = False

    def _procesar_estado_trayectoria(self, mensaje: String) -> None:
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
            if self._trayectoria_activa:
                self._reiniciar_referencia_temporal()
                self._run_id = ""
                self._trajectory_id = "sin_identificar"
                self._motion_type = "sin_identificar"
            self._trayectoria_activa = False
            return

        campos_texto = ("run_id", "trajectory_id", "motion_type")
        if not all(
            isinstance(estado.get(campo), str) and estado[campo].strip()
            for campo in campos_texto
        ):
            self.get_logger().warning(
                "Se ignoró un estado de trayectoria sin "
                "identificadores válidos."
            )
            return

        nuevos_identificadores = tuple(
            estado[campo] for campo in campos_texto
        )
        identificadores_actuales = (
            self._run_id,
            self._trajectory_id,
            self._motion_type,
        )
        if (
            not self._trayectoria_activa
            or nuevos_identificadores != identificadores_actuales
        ):
            self._reiniciar_referencia_temporal()

        self._trayectoria_activa = True
        self._run_id, self._trajectory_id, self._motion_type = (
            nuevos_identificadores
        )

    def _callback(self, mensaje: JointState) -> None:
        if len(mensaje.name) != len(mensaje.position):
            self.get_logger().warning(
                "La muestra tiene distinto número de nombres y posiciones."
            )
            return

        indices = {
            nombre: indice
            for indice, nombre in enumerate(mensaje.name)
            if nombre in ARTICULACIONES_ROBOT
        }
        if not indices:
            return
        if len(indices) != len(ARTICULACIONES_ROBOT):
            self.get_logger().warning(
                "Se recibió una muestra parcial de las "
                "articulaciones del brazo."
            )
            return

        posiciones = {
            nombre: float(mensaje.position[indice])
            for nombre, indice in indices.items()
        }
        if not all(math.isfinite(valor) for valor in posiciones.values()):
            self.get_logger().warning(
                "Se ignoró una muestra con posiciones no finitas."
            )
            return

        sello = mensaje.header.stamp
        tiempo_ns = sello.sec * NANOSEGUNDOS_POR_SEGUNDO + sello.nanosec
        if self._ultimo_tiempo_ns is not None:
            if tiempo_ns == self._ultimo_tiempo_ns:
                self.get_logger().warning(
                    "Se ignoró una muestra con una marca de tiempo repetida."
                )
                return
            if tiempo_ns < self._ultimo_tiempo_ns:
                self.get_logger().warning(
                    "La marca de tiempo retrocedió; "
                    "se reinició la referencia."
                )
                self._reiniciar_referencia_temporal()

        delta_t: float | None = None
        if self._ultimo_tiempo_ns is not None:
            delta_t = (
                tiempo_ns - self._ultimo_tiempo_ns
            ) / NANOSEGUNDOS_POR_SEGUNDO

        velocidades_publicadas_validas = len(mensaje.velocity) == len(
            mensaje.name
        )
        velocidades: dict[str, float | None] = {}
        if velocidades_publicadas_validas:
            velocidades = {
                nombre: float(mensaje.velocity[indice])
                for nombre, indice in indices.items()
            }
            velocidades_publicadas_validas = all(
                valor is not None and math.isfinite(valor)
                for valor in velocidades.values()
            )

        if not velocidades_publicadas_validas:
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
        en_movimiento = movimiento_por_posicion or movimiento_por_velocidad

        if en_movimiento and not self._en_movimiento:
            if not self._trayectoria_activa:
                self._numero_trayectoria_automatica += 1
                self._run_id = "automatico"
                self._trajectory_id = (
                    f"trayectoria_{self._numero_trayectoria_automatica:04d}"
                )
                self._motion_type = "movimiento_detectado"
            self.get_logger().info(
                "Movimiento detectado; comienza el registro de muestras."
            )
        elif self._en_movimiento and not en_movimiento:
            self.get_logger().info(
                "Movimiento detenido; se pausa el registro de muestras."
            )
            if not self._trayectoria_activa:
                self._run_id = ""
                self._trajectory_id = "sin_identificar"
                self._motion_type = "sin_identificar"
        self._en_movimiento = en_movimiento

        if en_movimiento:
            muestra_articulacion: dict[str, object] = {
                "tiempo": (
                    sello.sec
                    + sello.nanosec / NANOSEGUNDOS_POR_SEGUNDO
                ),
                "run_id": self._run_id,
                "trajectory_id": self._trajectory_id,
                "motion_type": self._motion_type,
                "posiciones": posiciones,
                "velocidades": velocidades,
                "aceleraciones": aceleraciones,
            }
            self.lista_articulaciones.append(muestra_articulacion)

            for nombre in ARTICULACIONES_ROBOT:
                self._escritor_csv.writerow(
                    {
                        "run_id": self._run_id,
                        "trajectory_id": self._trajectory_id,
                        "motion_type": self._motion_type,
                        "stamp_sec": sello.sec,
                        "stamp_nanosec": sello.nanosec,
                        "joint_name": nombre,
                        "position_rad": posiciones[nombre],
                        "velocity_rad_s": velocidades[nombre],
                        "acceleration_rad_s2": aceleraciones[nombre],
                    }
                )
            self._archivo_csv.flush()
            self._filas_guardadas += len(ARTICULACIONES_ROBOT)

            tiempo_relativo = (
                float(muestra_articulacion["tiempo"])
                - float(self.lista_articulaciones[0]["tiempo"])
            )
            posiciones_redondeadas = {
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

    def destroy_node(self) -> bool:
        if not self._archivo_csv.closed:
            self._archivo_csv.flush()
            self._archivo_csv.close()
            self.get_logger().info(
                f"Filas guardadas: {self._filas_guardadas}. "
                f"Archivo: {self._ruta_csv}"
            )
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    nodo = SuscriptorArticulaciones()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
