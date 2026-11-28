# Práctica 2 – Cámara y calibración con ROS 2

## Configuración inicial (solo la primera vez)

### 1. Instalar usbipd
PowerShell **como administrador**:
```powershell
wsl --update
winget install usbipd
```
Cierra PowerShell y vuelve a abrirlo como administrador.

### 2. Cámara
```powershell
usbipd list
```
Busca la cámara que vas a utilizar  y apunta su BUSID (número como 1-1 o 1-2):

| Cámara | BUSID |
|---|---|
...
| HD USB Camera | `1-X` |

```powershell
usbipd bind --busid 1-X    (CAMBIAR A TU BUSID)
```

### 3. Instalar camera_calibration
Para reconstruir la imagen:
```powershell
docker build -f dockerfiles/Dockerfile_novnc -t mucsi_26_27_desktop_novnc .
```

---

## Arrancar el entorno

### 1. Abrir Docker Desktop
Esperar a que ponga **Engine running**.

### 2. Conectar la cámara a WSL
PowerShell **como administrador**:
```powershell
usbipd attach --wsl --busid 1-X    (CAMBIAR A TU BUSID)
wsl -d docker-desktop ls /dev/video*
```

### 3. Arrancar el contenedor
PowerShell normal:
```powershell
cd tuRuta\ros2_mucsi_26_27
docker compose up -d desktop
```
Abrir http://localhost:6081 en el navegador.

### 4. Compilar (si has cambiado código)
En una terminal en VSCode
```bash
cd ~/ros_workspace
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

---

## Punto 1 – Publicador de imágenes

Terminal 1:
```bash
source ~/ros_workspace/install/setup.bash
ros2 launch practica2 camara.launch.py dispositivo:=/dev/video0     (CAMBIA DEPENDIENDO DE TU DISPOSITIVO)
```
La imagen se ve en http://localhost:6081.

Terminal 2:
```bash
source ~/ros_workspace/install/setup.bash
ros2 topic list
ros2 topic hz /usb_cam/image_raw
```

---

## Punto 3 – Calibración de la cámara

### 1. Terminal 1:
```bash
source ~/ros_workspace/install/setup.bash
ros2 launch practica2 camara.launch.py dispositivo:=/dev/video0    (CAMBIA DEPENDIENDO DE TU DISPOSITIVO)
```

### 2. Terminal 2:
```bash
rm -rf /tmp/calib /tmp/calibrationdata.tar.gz
source ~/ros_workspace/install/setup.bash
ros2 launch practica2 calibracion.launch.py patron:=8x6 tamano_cuadro:=0.025
```
Se abre la ventana **display** en http://localhost:6081 y calibrar.


Una vez calibrado para comprobar que se guardó:
```bash
ls -l /tmp/calibrationdata.tar.gz
```

### 3. Guardar yaml
Terminar la terminal 2.
```bash
mkdir -p /tmp/calib
tar -xzf /tmp/calibrationdata.tar.gz -C /tmp/calib
cp /tmp/calib/ost.yaml ~/ros_workspace/src/practica2/config/calibracion_camara.yaml
sed -i 's/camera_name: .*/camera_name: usb_cam/' ~/ros_workspace/src/practica2/config/calibracion_camara.yaml
cat ~/ros_workspace/src/practica2/config/calibracion_camara.yaml
```

---

## Al terminar

1. Terminar todas las terminales.
2. Parar el contenedor:
   ```powershell
   .\lab.bat parar
   ```
3. Devolver la cámara a Windows (PowerShell como administrador):
   ```powershell
   usbipd detach --busid <BUSID>
   ```

---
