# ANDA Replay Lab

Replay Lab usa rosbag2 como formato de intercambio. Conserva los mensajes
`sensor_msgs/Image` y `sensor_msgs/CameraInfo` completos, incluidos los headers
de origen. El grabador nativo de rosbag2 se encarga del descubrimiento, QoS y
escritura. El reproductor del laboratorio lee el bag y publica a la cadencia
registrada, con espera por los consumidores y remapeo de los flujos.

En una terminal con ROS 2 Jazzy y el workspace cargado:

```bash
mkdir -p .replay-lab
./scripts/replay-lab synthetic .replay-lab/fija --scene static
./scripts/replay-lab synthetic .replay-lab/movimiento --scene motion
ros2 bag info .replay-lab/fija
```

Para alimentar los nodos existentes, inicia `ros2 launch anda_ar_v02
anda_v02.launch.py start_camera:=false gui:=false` y ejecuta
`./scripts/replay-lab play .replay-lab/fija` en el mismo dominio ROS.

Con un publicador de cámara calibrada activo, ejecuta
`./scripts/replay-lab record .replay-lab/captura` y termina la grabación con
Ctrl+C. También puedes indicar `--image-topic`, `--info-topic`,
`--pose-topic` y `--imu-topic` en la grabación y en la reproducción.
