#!/usr/bin/env python3
"""Devuelve el robot a la pose de articulaciones inicial de la simulacion."""

from math import pi
from uuid import uuid4

import rclpy

from ejemplos.control_robot import ControlRobot


POSICIONES_INICIALES = [0.0, -pi / 2, 0.0, -pi / 2, 0.0, 0.0]
ID_TRAYECTORIA = "volver_posicion_inicial"


def main(args: list[str] | None = None) -> None:
    """Mueve el robot a la configuracion articular de inicio."""
    rclpy.init(args=args)
    robot: ControlRobot | None = None

    try:
        robot = ControlRobot()
        run_id = uuid4().hex
        robot.get_logger().info(
            "Volviendo el robot a la posicion inicial de la simulacion."
        )
        robot.publicar_estado_trayectoria(
            run_id, ID_TRAYECTORIA, "joint", True
        )
        try:
            if robot.mover_articulaciones(POSICIONES_INICIALES):
                robot.get_logger().info(
                    "El robot ha vuelto a la posicion inicial."
                )
            else:
                robot.get_logger().error(
                    "No se pudo completar el retorno a la posicion inicial."
                )
        finally:
            robot.publicar_estado_trayectoria(
                run_id, ID_TRAYECTORIA, "joint", False
            )

    finally:
        if robot is not None:
            robot.cerrar()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
