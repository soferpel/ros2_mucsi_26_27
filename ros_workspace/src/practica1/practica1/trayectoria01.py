#!/usr/bin/env python3
"""Ejecuta una trayectoria con movimiento Joint."""

from typing import Callable
from uuid import uuid4
from math import pi

import rclpy


from ejemplos.control_robot import ControlRobot


POSICIONES_JOINT_TRAYECTORIA_01 = [pi / 6, -pi / 3, -2 * pi / 3, -pi / 2, pi / 2, 0.0,]


class Trayectoria01:
    """Ejecuta un movimiento Joint usando el controlador de MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        """Guarda el controlador que ejecutará la trayectoria."""
        self._robot = robot
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:
        """Ejecuta el movimiento Joint."""

        self._robot.get_logger().info(
            "Iniciando trayectoria_01: movimiento Joint."
        )

        if not self._ejecutar_segmento(
            "joint",
            lambda: self._robot.mover_articulaciones(
                POSICIONES_JOINT_TRAYECTORIA_01
            ),
        ):
            self._robot.get_logger().error(
                "No se pudo completar el movimiento Joint de trayectoria_01."
            )
            return False

        self._robot.get_logger().info(
            "Trayectoria_01 completada correctamente."
        )

        return True

    def _ejecutar_segmento(
        self,
        tipo_movimiento: str,
        accion: Callable[[], bool],
    ) -> bool:
        """Etiqueta el movimiento mientras se ejecuta y siempre lo desmarca."""

        self._robot.publicar_estado_trayectoria(self._run_id, "trayectoria_01", tipo_movimiento, True,)
        try:
            return accion()
        finally:
            self._robot.publicar_estado_trayectoria(self._run_id, "trayectoria_01", tipo_movimiento, False,)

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
