#!/usr/bin/env python3
"""Ejecuta una trayectoria con movimiento Lineal."""

from copy import deepcopy
from math import pi
from typing import Callable
from uuid import uuid4

import rclpy
from geometry_msgs.msg import Pose

from ejemplos.control_robot import ControlRobot


NOMBRE_TRAYECTORIA = "trayectoria_02"
TIPO_MOVIMIENTO_JOINT = "joint"
TIPO_MOVIMIENTO_LINEAL = "lineal"

# Configuración articular (rad) desde la que parte el movimiento lineal
POSICIONES_JOINT_TRAYECTORIA_02 = [0.0, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0]
DESPLAZAMIENTO_LINEAL_M = 0.04


class Trayectoria02:
    """Ejecuta un movimiento Lineal usando el controlador de MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        """Guarda el controlador que ejecutará la trayectoria."""
        self._robot = robot
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:
        """Coloca el robot en la posición inicial y ejecuta el movimiento Lineal."""
        self._robot.get_logger().info(
            f"Iniciando {NOMBRE_TRAYECTORIA}: movimiento Lineal."
        )

        if not self._ejecutar_segmento(
            TIPO_MOVIMIENTO_JOINT,
            lambda: self._robot.mover_articulaciones(
                POSICIONES_JOINT_TRAYECTORIA_02
            ),
        ):
            self._robot.get_logger().error(
                "No se pudo colocar el robot en la posición inicial."
            )
            return False

        # Las poses se calculan después del movimiento Joint para partir de la posición real del robot y no de la de una ejecución anterior
        if not self._ejecutar_segmento(
            TIPO_MOVIMIENTO_LINEAL,
            lambda: self._robot.mover_trayectoria(
                self._crear_poses_lineales()
            ),
        ):
            self._robot.get_logger().error(
                f"No se pudo completar el movimiento Lineal de "
                f"{NOMBRE_TRAYECTORIA}."
            )
            return False

        self._robot.get_logger().info(
            f"{NOMBRE_TRAYECTORIA} completada correctamente."
        )
        return True

    def _crear_poses_lineales(self) -> list[Pose]:
        """Crea un recorrido corto en L que termina en la pose inicial del tramo."""
        pose_inicial = self._robot.pose_actual()

        # deepcopy evita modificar la pose original
        pose_superior = deepcopy(pose_inicial)
        pose_superior.position.z += DESPLAZAMIENTO_LINEAL_M

        pose_lateral = deepcopy(pose_superior)
        pose_lateral.position.y += DESPLAZAMIENTO_LINEAL_M

        return [pose_superior, pose_lateral, pose_inicial]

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
        trayectoria = Trayectoria02(robot)
        trayectoria.ejecutar()
    finally:
        if robot is not None:
            robot.cerrar()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()