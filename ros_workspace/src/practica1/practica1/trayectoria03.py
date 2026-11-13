#!/usr/bin/env python3
"""Ejecuta una trayectoria con movimientos Joint, Lineales y Circulares."""

from copy import deepcopy
from math import cos, pi, sin
from typing import Callable
from uuid import uuid4

import rclpy
from geometry_msgs.msg import Pose

from ejemplos.control_robot import ControlRobot


POSICIONES_JOINT_TRAYECTORIA_03 = [0.0, -pi / 2, -pi / 2, -pi / 2, pi / 2, 0.0]
DESPLAZAMIENTO_LINEAL_M = 0.04
RADIO_CIRCULO_M = 0.02
NUM_SEGMENTOS_CIRCULO = 36


class Trayectoria03:
    """Ejecuta tres segmentos de movimiento usando el controlador de MoveIt."""

    def __init__(self, robot: ControlRobot) -> None:
        """Guarda el controlador que ejecutará los segmentos de la trayectoria."""
        self._robot = robot
        self._run_id = uuid4().hex

    def ejecutar(self) -> bool:
        """Ejecuta en orden los movimientos Joint, Lineal y Circular."""
        self._robot.get_logger().info(
            "Iniciando trayectoria_03: movimiento Joint."
        )
        if not self._ejecutar_segmento(
            "joint",
            lambda: self._robot.mover_articulaciones(
                POSICIONES_JOINT_TRAYECTORIA_03
            ),
        ):
            self._robot.get_logger().error(
                "No se pudo completar el movimiento Joint de trayectoria_03."
            )
            return False

        self._robot.get_logger().info(
            "Iniciando el movimiento Lineal de trayectoria_03."
        )
        if not self._ejecutar_segmento(
            "lineal",
            lambda: self._robot.mover_trayectoria(self._crear_poses_lineales()),
        ):
            self._robot.get_logger().error(
                "No se pudo completar el movimiento Lineal de trayectoria_03."
            )
            return False

        self._robot.get_logger().info(
            "Iniciando el movimiento Circular de trayectoria_03."
        )
        if not self._ejecutar_segmento(
            "circular",
            lambda: self._robot.mover_trayectoria(self._crear_poses_circulares()),
        ):
            self._robot.get_logger().error(
                "No se pudo completar el movimiento Circular de trayectoria_03."
            )
            return False

        self._robot.get_logger().info("Trayectoria_03 completada correctamente.")
        return True

    def _ejecutar_segmento(
        self,
        tipo_movimiento: str,
        accion: Callable[[], bool],
    ) -> bool:
        """Etiqueta un segmento mientras se ejecuta y siempre lo desmarca."""
        self._robot.publicar_estado_trayectoria(
            self._run_id,
            "trayectoria_03",
            tipo_movimiento,
            True,
        )
        try:
            return accion()
        finally:
            self._robot.publicar_estado_trayectoria(
                self._run_id,
                "trayectoria_03",
                tipo_movimiento,
                False,
            )

    def _crear_poses_lineales(self) -> list[Pose]:
        """Crea un recorrido corto en L y termina en la pose inicial del tramo."""
        pose_inicial = self._robot.pose_actual()
        pose_superior = deepcopy(pose_inicial)
        pose_superior.position.z += DESPLAZAMIENTO_LINEAL_M

        pose_lateral = deepcopy(pose_superior)
        pose_lateral.position.y += DESPLAZAMIENTO_LINEAL_M

        return [pose_superior, pose_lateral, pose_inicial]

    def _crear_poses_circulares(self) -> list[Pose]:
        """Genera puntos de un círculo horizontal desde la pose actual."""
        pose_inicial = self._robot.pose_actual()
        centro_x = pose_inicial.position.x - RADIO_CIRCULO_M
        centro_y = pose_inicial.position.y
        poses: list[Pose] = []

        for segmento in range(1, NUM_SEGMENTOS_CIRCULO + 1):
            angulo = 2.0 * pi * segmento / NUM_SEGMENTOS_CIRCULO
            pose = deepcopy(pose_inicial)
            pose.position.x = centro_x + RADIO_CIRCULO_M * cos(angulo)
            pose.position.y = centro_y + RADIO_CIRCULO_M * sin(angulo)
            poses.append(pose)

        return poses


def main(args: list[str] | None = None) -> None:
    """Inicializa ROS 2, ejecuta la trayectoria y cierra el controlador."""
    rclpy.init(args=args)
    robot: ControlRobot | None = None
    try:
        robot = ControlRobot()
        trayectoria = Trayectoria03(robot)
        trayectoria.ejecutar()
    finally:
        if robot is not None:
            robot.cerrar()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()