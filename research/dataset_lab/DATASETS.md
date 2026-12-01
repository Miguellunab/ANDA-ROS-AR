# Selección de fuentes para ANDA Dataset Lab

## Secuencias probadas

| Caso | Ventana de la fuente | Condición | Referencias disponibles |
| --- | --- | --- | --- |
| `tum-floor` | 0–14 s | Barrido de madera con textura, silla, ruedas, cables y muebles | RGB-D, intrínsecos, mocap 6DoF y acelerómetro |
| `tum-walking` | 3–17 s | Dos personas cruzan una oficina con silla y mesas. Cámara casi fija | RGB-D, intrínsecos y mocap 6DoF |
| `tum-turn` | 4–19 s | Giro de robot Pioneer entre mobiliario | RGB-D, intrínsecos, mocap 6DoF y acelerómetro |
| `eth-light` | 23–39 s | Encendido de luz y caída de luminancia mientras se recorren mesas | RGB-D sincronizado, intrínsecos y giroscopio/acelerómetro. El split de test reserva la pose |
| `citec` | 45–59 s | Primera persona en vestíbulo y pasillo con giros, gente y cambios de exposición | MP4 transcodificado, con marcador de mirada en la fuente |
| `riverside` | 5–17 s | Paseo exterior vertical por sendero rural | MP4 transcodificado |

- **TUM RGB-D** contiene desplazamientos y giros RGB-D reales con mocap de
  referencia. Jürgen Sturm, Nikolas Engelhard, Felix Endres, Wolfram
  Burgard y Daniel Cremers, *A Benchmark for the Evaluation of RGB-D SLAM
  Systems*, IROS 2012. Datos CC BY 4.0. Los TGZ de las tres secuencias
  ocupan aproximadamente 1,75 GiB en conjunto. [Proyecto y licencia](https://cvg.cit.tum.de/data/datasets/rgbd-dataset).
  [Secuencias](https://webshare.cvg.cit.tum.de/g/rgbd/dataset/).
  [Calibración y formato](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/file_formats).
- **ETH3D SLAM** permite seleccionar componentes monoculares, de
  profundidad e inerciales por separado. T. Schöps, T. Sattler y M.
  Pollefeys, *BAD SLAM*, CVPR 2019. Los datos están bajo CC BY-NC-SA 4.0.
  Los tres archivos de `desk_global_light_changes` ocupan unos 720 MiB.
  [Proyecto y licencia](https://www.eth3d.net/).
  [Catálogo](https://www.eth3d.net/slam_datasets).
  [Formato](https://www.eth3d.net/slam_documentation).
- **CITEC** es una grabación de prueba de un eyetracker Tobii subida por
  Rüdiger Müller (Rm1911), CC BY-SA 4.0. El MP4 de entrada está recortado,
  sin audio y transcodificado. El vídeo local de salida añade las guías de
  ANDA. [Ficha original](https://commons.wikimedia.org/wiki/File:Eyetracker_Walk_through_CITEC_Bielefeld.ogv).
- **Riverside** es *Walking along a rural riverside path in Japan
  June2025*, de Shironsilentpond, CC BY 4.0. El MP4 tiene recorte temporal,
  reducción de resolución y audio eliminado. El vídeo local de salida
  añade las guías de ANDA. [Ficha original](https://commons.wikimedia.org/wiki/File:Walking_along_a_rural_riverside_path_in_Japan_June2025.webm).

## Candidatos para ampliar cobertura

| Fuente | Recorte sugerido y utilidad | Restricción para esta matriz |
| --- | --- | --- |
| OpenLORIS-Scene | 10–20 s de `corridor1-1` o `office1-6` para giros, geometría repetitiva y relocalización entre recorridos. D435i con RGB-D alineado e IMU. La referencia del robot requiere componer las extrínsecas a cámara | `corridor1-1.7z` publicado pesa 13,9 GB. CC BY-ND 4.0 para los datos. Los derivados se quedan en local |
| Ego4D | Un clip filtrado que incluya salida al exterior, sombra o escalera y personas. Buen sustituto visual de una cámara a altura de cabeza | Solicitud de acceso mediante Lab22. La IMU existe en un subconjunto y el MP4 canónico puede haber perdido metadatos. No se solicitó acceso |
| KITTI Raw | Una ventana Sync+Rectified de entorno residencial con sombras y peatones. RGB estéreo, LiDAR, GPS/IMU y extrínsecas | CC BY-NC-SA 3.0, registro para descarga. Perspectiva de vehículo y no de peatón |
| EuRoC MAV | Ventana Vicon Room para probar cambios de orientación y sincronización RGB–pose–IMU | Estéreo monocromo aéreo. Repositorio de ETH con uso no comercial y archivos agrupados por sala |
| Microsoft 7-Scenes | `Stairs` y `Office` para discontinuidades del piso. Pose de KinectFusion como referencia adicional | La pose se estima de reconstrucción RGB-D. Requiere conversión de sus matrices y registro de profundidad |

[OpenLORIS-Scene y sensores](https://lifelong-robotic-vision.github.io/dataset/scene) ·
[Descarga y licencia OpenLORIS](https://github.com/lifelong-robotic-vision/OpenLORIS-Scene/blob/master/download.md) ·
[Tamaños publicados en Hugging Face](https://huggingface.co/datasets/shixuesong/openloris-scene/tree/main/package) ·
[Acceso Ego4D](https://www.lab22.ai/ego4d) ·
[Vídeo e IMU de Ego4D](https://ego4d-data.org/docs/data/videos/) ·
[KITTI Raw](https://www.cvlibs.net/datasets/kitti/raw_data.php) ·
[Licencia KITTI](https://www.cvlibs.net/datasets/kitti/) ·
[EuRoC en ETH Research Collection](https://doi.org/10.3929/ethz-b-000690084) ·
[Microsoft 7-Scenes](https://www.microsoft.com/en-us/research/project/rgb-d-dataset-7-scenes/).

El catálogo versionado guarda enlaces públicos, límites de descarga y
SHA-256. Las métricas agregadas se versionan junto al código. Fuentes,
bags, imágenes y vídeos generados se almacenan bajo `.dataset-lab/`.
