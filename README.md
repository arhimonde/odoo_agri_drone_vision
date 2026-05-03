# Agri Drone Vision (ROS2 Humble)

Este proyecto es un sistema avanzado de visión para drones de agricultura de precisión, diseñado para ejecutarse en un **NVIDIA Jetson Orin Nano** utilizando **ROS2 Humble**. El sistema utiliza **YOLOv8-obb** (Oriented Bounding Boxes) para detectar plagas y malezas, calculando su ubicación geográfica exacta en tiempo real.

## 🚀 Características Principales

1.  **Detección con YOLOv8-obb**: Utiliza cajas delimitadoras orientadas para una detección más precisa de objetos con rotación (como plantas o insectos vistos desde el aire).
2.  **Geolocalización en Tiempo Real**: Traduce las coordenadas de los píxeles en la imagen a coordenadas GPS reales (`Latitud` y `Longitud`) utilizando la altitud del dron y un modelo de proyección de cámara pinhole.
3.  **Registro de Mapas GeoJSON**: Genera automáticamente un archivo `agri_drone_map.geojson` con las ubicaciones de todos los objetivos detectados para su posterior análisis en software GIS (como QGIS o Google Earth).
4.  **Integración con MAVROS**: Se suscribe a los tópicos globales de posición para obtener telemetría precisa del dron.
5.  **Sistema de Guardado Seguro**: Implementa un mecanismo de guardado atómico para evitar la pérdida de datos en caso de fallos de alimentación del dron.

## 🛠️ Requisitos e Instalación

### Dependencias
- ROS2 Humble
- Ultralytics (YOLOv8)
- OpenCV
- CvBridge
- MAVROS

### Instalación

1.  Clona el repositorio en tu espacio de trabajo de ROS2:
    ```bash
    cd ~/ros2_ws/src
    git clone https://github.com/arhimonde/odoo_agri_drone_vision.git
    ```

2.  Instala las dependencias de Python:
    ```bash
    pip install ultralytics opencv-python numpy
    ```

3.  Construye el paquete:
    ```bash
    cd ~/ros2_ws
    colcon build --packages-select agri_drone_vision
    source install/setup.bash
    ```

## 🚁 Uso

Para iniciar el nodo de visión y procesamiento:

```bash
ros2 launch agri_drone_vision agri_vision.launch.py
```

El sistema comenzará a procesar el flujo de `/camera/image_raw`, detectará objetivos con una confianza superior al 0.65 y mostrará las coordenadas geocodificadas en la terminal.

## 📂 Estructura del Paquete

- `agri_drone_vision/pest_detector_node.py`: El nodo principal de ROS2.
- `agri_drone_vision/map_generator.py`: Generador dinámico de archivos GeoJSON.
- `launch/agri_vision.launch.py`: Archivo de lanzamiento para facilitar la ejecución.
- `agri_drone_map.geojson`: Archivo de salida con los datos de geolocalización.

## ⚖️ Licencia
Este proyecto es de código abierto bajo la licencia MIT.
