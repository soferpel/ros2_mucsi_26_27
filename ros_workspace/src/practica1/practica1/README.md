Vale, para la practica:

1. Abrir docker desktop (aplicación)
2. Darle play al contenedor (solo debe haber uno)
3. Ejecutar localhost:6081 e iniciar sesion en laboratorio
4. Abrir VSCode, en la barra de la izq (extensiones) ir a contenedores y en el contenedor click derecho y "Attach to VisualStudio bla bla bla"
5. Cerrar el VSCode anterior
6. Abrir terminal y poner 
source /home/laboratorio/ros_workspace/install/setup.bash

(sino ir al readme del repo del profe y mirar pto 5)

7. Poner
ros2 launch launcher_robots_lab_robotica sim_203.launch.py

8.Escribir en la terminal 
cd ~/ros_workspace/src/practica1

9.Poner este comando para que le bien la carpeta de ejemplos:
export PYTHONPATH=$PYTHONPATH:$(pwd)

10. Se abre el robot. 
11. Para ejecutar otro nodo, en paralelo abrir otra terminal y ejecutar el .py necesario