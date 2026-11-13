
#!/usr/bin/env python3
"""Ejecuta una trayectoria con movimiento Lineal."""

from copy import deepcopy
from math import pi
from typing import Callable
from uuid import uuid4

import rclpy
from geometry_msgs.msg import Pose

from ejemplos.control_robot import ControlRobot

POSICIONES_JOINT_INICIALES = [
    0.0, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0
]

DESPLAZAMIENTO_LINEAL_M = 0.04

class Trayectoria02:
    """Ejecuta un movimiento Lineal usando MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        self._robot = robot
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:

        self._robot.get_logger().info(
            "Iniciando trayectoria_02: movimiento Lineal."
        )

        if not self._ejecutar_segmento(
            "joint",
            lambda: self._robot.mover_articulaciones(
                POSICIONES_JOINT_INICIALES
            ),
        ):
            self._robot.get_logger().error(
                "No se pudo colocar el robot en la posición inicial."
            )
            return False

        if not self._ejecutar_segmento(
            "lineal",
            lambda: self._robot.mover_trayectoria(
                self._crear_poses_lineales()
            ),
        ):
            self._robot.get_logger().error(
                "No se pudo completar el movimiento Lineal de trayectoria_02."
            )
            return False

        self._robot.get_logger().info(
            "Trayectoria_02 completada correctamente."
        )
        return True

    def _crear_poses_lineales(self) -> list[Pose]:
        pose_inicial = self._robot.pose_actual()
        pose_superior = deepcopy(pose_inicial)

        pose_superior.position.z += DESPLAZAMIENTO_LINEAL_M
        pose_lateral = deepcopy(pose_superior)
        pose_lateral.position.y += DESPLAZAMIENTO_LINEAL_M
        return [
            pose_superior,
            pose_lateral,
            pose_inicial,
        ]

    def _ejecutar_segmento(
        self,
        tipo_movimiento: str,
        accion: Callable[[], bool],
    ) -> bool:

        self._robot.publicar_estado_trayectoria(
            self._run_id,
            "trayectoria_02",
            tipo_movimiento,
            True,
        )

        try:
            return accion()
        finally:
            self._robot.publicar_estado_trayectoria(
                self._run_id,
                "trayectoria_02",
                tipo_movimiento,
                False,
            )

def main(args: list[str] | None = None) -> None:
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
