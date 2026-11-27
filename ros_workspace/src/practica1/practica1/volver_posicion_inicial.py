#!/usr/bin/env python3
"""Devuelve el robot a la pose de articulaciones inicial de la simulación."""

from math import pi
from uuid import uuid4

import rclpy

from ejemplos.control_robot import ControlRobot

NOMBRE_TRAYECTORIA = "volver_posicion_inicial"
TIPO_MOVIMIENTO_JOINT = "joint"

# Configuración articular (rad) con la que arranca la simulación
POSICIONES_JOINT_INICIALES = [0.0, -pi / 2, 0.0, -pi / 2, 0.0, 0.0]

class VolverPosicionInicial:
    """Lleva el robot a su configuración articular de inicio con MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        """Guarda el controlador que ejecutará el movimiento."""
        self._robot = robot
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:
        """Mueve el robot a la posición inicial y devuelve True si lo logra."""
        self._robot.get_logger().info(
            "Volviendo el robot a la posición inicial de la simulación."
        )

        self._robot.publicar_estado_trayectoria(
            self._run_id, NOMBRE_TRAYECTORIA, TIPO_MOVIMIENTO_JOINT, True
        )
        try:
            movimiento_completado = self._robot.mover_articulaciones(
                POSICIONES_JOINT_INICIALES
            )
        finally:
            # Se desmarca siempre, incluso si el movimiento lanza una excepción
            self._robot.publicar_estado_trayectoria(
                self._run_id, NOMBRE_TRAYECTORIA, TIPO_MOVIMIENTO_JOINT, False
            )

        if movimiento_completado:
            self._robot.get_logger().info(
                "El robot ha vuelto a la posición inicial."
            )
        else:
            self._robot.get_logger().error(
                "No se pudo completar el retorno a la posición inicial."
            )
        return movimiento_completado

def main(args: list[str] | None = None) -> None:
    """Inicializa ROS 2, ejecuta el retorno y cierra el controlador."""
    rclpy.init(args=args)
    robot: ControlRobot | None = None

    try:
        robot = ControlRobot()
        VolverPosicionInicial(robot).ejecutar()
    finally:
        if robot is not None:
            robot.cerrar()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()