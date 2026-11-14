Vale, para la practica:

1. Abrir docker desktop (aplicación)
2. Darle play al contenedor (solo debe haber uno)
3. Ejecutar localhost:6081 e iniciar sesion en laboratorio
4. Abrir VSCode, en la barra de la izq (extensiones) ir a contenedores y en el contenedor click derecho y "Attach to VisualStudio bla bla bla"
5. Cerrar el VSCode anterior
6. Abrir una terminal y poner
    colcon build

7. Abrir terminales (4 en total):
    1. Terminal labo:

    cd ~/ros_workspace
    source install/setup.bash
    ros2 launch launcher_robots_lab_robotica sim_203.launch.py

    2. Terminal nodo_suscriptor

    cd ~/ros_workspace
    source install/setup.bash
    python src/practica1/practica1/nodoSuscriptor.py

    3. Terminal mensajes:

    cd ~/ros_workspace
    source install/setup.bash
    ros2 topic echo /practica1/joint_kinematics

    4. Terminal trayectorias:

    cd ~/ros_workspace
    source install/setup.bash
    cd ~/ros_workspace/src/practica1
    export PYTHONPATH=$PYTHONPATH:$(pwd)
    python src/practica1/practica1/trayectoria0X.py


