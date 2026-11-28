#!/usr/bin/env python3
"""Ejecuta una trayectoria con movimiento Joint."""

from math import pi
from typing import Callable
from uuid import uuid4

import rclpy

from ejemplos.control_robot import ControlRobot


NOMBRE_TRAYECTORIA = "trayectoria_01"
TIPO_MOVIMIENTO_JOINT = "joint"

# Posiciones objetivo (rad) de las seis articulaciones
POSICIONES_JOINT_TRAYECTORIA_01 = [ pi / 6, -pi / 3, -2 * pi / 3, -pi / 2, pi / 2, 0.0]


class Trayectoria01:
    """Ejecuta un movimiento Joint usando el controlador de MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        """Guarda el controlador que ejecutará la trayectoria."""
        self._robot = robot
        # Identifica esta ejecución para distinguirla de otras en el estado publicado
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:
        """Ejecuta el movimiento Joint y devuelve True si se complet."""
        self._robot.get_logger().info(
            f"Iniciando {NOMBRE_TRAYECTORIA}: movimiento Joint."
        )

        if not self._ejecutar_segmento(
            TIPO_MOVIMIENTO_JOINT,
            lambda: self._robot.mover_articulaciones(
                POSICIONES_JOINT_TRAYECTORIA_01
            ),
        ):
            self._robot.get_logger().error(
                f"No se pudo completar el movimiento Joint de "
                f"{NOMBRE_TRAYECTORIA}."
            )
            return False

        self._robot.get_logger().info(
            f"{NOMBRE_TRAYECTORIA} completada correctamente."
        )
        return True

    def _ejecutar_segmento(
        self,
        tipo_movimiento: str,
        accion: Callable[[], bool],
    ) -> bool:
        """Etiqueta un segmento mientras se ejecuta y siempre lo desmarca."""
        self._robot.publicar_estado_trayectoria(
            self._run_id, NOMBRE_TRAYECTORIA, tipo_movimiento, True
        )
        try:
            return accion()
        finally:
            # El desmarcado va en finally para que no quede activo si la acción falla
            self._robot.publicar_estado_trayectoria(
                self._run_id, NOMBRE_TRAYECTORIA, tipo_movimiento, False
            )

def main(args: list[str] | None = None) -> None:
    """Inicializa ROS 2, ejecuta la trayectoria y cierra el controlador."""
    rclpy.init(args=args)
    robot: ControlRobot | None = None

    try:
        robot = ControlRobot()
        trayectoria = Trayectoria01(robot)
        trayectoria.ejecutar()
    finally:
        if robot is not None:
            robot.cerrar()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()