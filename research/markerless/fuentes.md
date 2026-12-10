# Fuentes de la investigación

Consultadas el 1 de diciembre de 2026. Las fuentes de hardware describen capacidades publicadas. Las cifras reproducidas aquí proceden del [ensayo sintético](resultados.json) y no certifican el dispositivo.

## VITURE y placas

- VITURE, **Luma Ultra XR/AR Glasses**. Ficha de la RGB frontal, cámaras laterales y seguimiento espacial. El texto comercial describe su función y la referencia C delimita las señales disponibles. [Producto](https://www.viture.com/en-US/product/viture-luma-ultra-xr-glasses)
- VITURE, **Glasses SDK**. Consultar *Supported Platforms*, *Carina (Luma Ultra)*, *Camera Overview*, *Stereo Tracking Cameras* y *API Reference*. Documenta Linux ARM64, el proveedor UVC, pose, IMU, VSync, exposición y callbacks laterales. La guía de *Pose Prediction* y la referencia de `xr_device_provider_get_gl_pose_carina` describen de forma contradictoria el parámetro de predicción. [Referencia oficial](https://www.viture.com/developer/glasses-sdk/glasses)
- VITURE, **Developer**. El formulario *Request VITURE XR Glasses SDK* solicita correo, plataforma, caso de uso y aceptación de licencia y privacidad antes de enviar el enlace. La documentación pública del SDK C se puede consultar directamente. [Portal](https://www.viture.com/developer) · [Licencia del SDK](https://www.viture.com/viture-sdk-license-agreement)
- VITURE, **XR SDK for Unity**. Requisitos del entorno Android/Pro Neckband y alcance de seguimiento según modelo. [Documentación de Unity](https://www.viture.com/en-US/developer/unity-sdk/unity)
- VITURE, **HDMI to USB-C Adapter Cable** y **HDMI XR Adapter**. Son accesorios distintos. El cable documenta datos desde USB-A para PC Windows. La ficha del HDMI XR Adapter especifica compatibilidad parcial para Luma Ultra. [Cable](https://www.viture.com/academy/adapters/hdmi-to-usb-c-adapter-cable) · [Adaptador](https://www.viture.com/academy/adapters/hdmi-xr-adapter)
- Raspberry Pi y Arduino, fichas de producto. CPU y conectividad de la Pi 4, y funciones de USB-C, MPU y MCU del UNO Q. [Raspberry Pi 4](https://pip-assets.raspberrypi.com/categories/545-raspberry-pi-4-model-b/documents/RP-008344-DS-7-raspberry-pi-4-product-brief.pdf) · [Arduino UNO Q](https://docs.arduino.cc/resources/datasheets/ABX00162-datasheet.pdf)

## Geometría, seguimiento y ROS 2

- OpenCV 4.x, **homografías** y **seguimiento**. Modelo para escenas planas y descomposición. API de Lucas–Kanade piramidal. [Homografías](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html) · [Seguimiento](https://docs.opencv.org/4.x/dc/d6b/group__video__track.html)
- OpenCV 4.x, **Camera Calibration and 3D Reconstruction**. Calibración monocular/estéreo, rectificación, triangulación, estimación de matriz esencial y pose PnP. [API calib3d](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) · [StereoSGBM](https://docs.opencv.org/4.x/d2/d85/classcv_1_1StereoSGBM.html)
- ROS, convenciones métrica y óptica y semántica de marcos de poses. [REP-103](https://www.ros.org/reps/rep-0103.html) · [REP-105](https://www.ros.org/reps/rep-0105.html)

## Odometría, escala y profundidad

- Scaramuzza y Fraundorfer, **Visual Odometry**, partes I y II. Geometría de dos vistas, ambigüedad de escala, correspondencias, estimación robusta y optimización. [Tutorial de los autores](https://rpg.ifi.uzh.ch/visual_odometry_tutorial.html)
- Tian et al., **Accurate and Robust Scale Recovery for Monocular Visual Odometry Based on Plane Geometry**, ICRA 2021. Recupera escala con altura constante y plano robusto en una ventana. Evalúa secuencias de vehículos. ANDA debe caracterizar la altura variable de una cámara en la cabeza. [Artículo](https://arxiv.org/abs/2101.05995)
- Qin, Li y Shen, **VINS-Mono**, y Campos et al., **ORB-SLAM3**. Inicialización y estimación visual-inercial, recuperación y reutilización de mapas. [VINS-Mono](https://arxiv.org/abs/1708.03852) · [ORB-SLAM3](https://arxiv.org/abs/2007.11898)
- ETH Zürich ASL, **Kalibr Camera–IMU Calibration**. Calibración espacial y temporal de la cámara respecto a la IMU. [Procedimiento](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration)
- Wofk et al., **FastDepth**, ICRA 2019. Codificador/decodificador ligero con experimentos en Jetson TX2 sobre NYU Depth V2. [Proyecto y artículo](https://fastdepth.mit.edu/)
- Yang et al., **Depth Anything V2**, NeurIPS 2024. El modelo Small tiene 24,8 M de parámetros. El repositorio distingue pesos relativos y variantes métricas entrenadas para interior y exterior. [Proyecto](https://github.com/DepthAnything/Depth-Anything-V2) · [Pesos métricos](https://github.com/DepthAnything/Depth-Anything-V2/tree/main/metric_depth)
