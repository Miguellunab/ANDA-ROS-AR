<div align="center">

# ANDA · ROS-AR

**Realidad aumentada para asistir la marcha**

Líneas verdes ancladas al suelo, vistas a través de unas gafas VITURE Luma Ultra, con metrónomo, música y guía por voz.

![Plataforma](https://img.shields.io/badge/plataforma-Arduino%20UNO%20Q%20%7C%20macOS-2ea44f)
![UNO Q](https://img.shields.io/badge/UNO%20Q-v0.3.0--preview-blue)
![macOS](https://img.shields.io/badge/macOS-v0.3.6--rc.1-blue)
![Estado](https://img.shields.io/badge/estado-prototipo-orange)

[Empezar](#empezar) · [Cómo funciona](#cómo-funciona) · [Versiones](#versiones) · [Continuar el proyecto](docs/CONTINUAR.md) · [Documentación](#documentación)

</div>

> [!IMPORTANT]
> ANDA es un prototipo de investigación y **no está validado clínicamente**. Se prueba en suelo plano y despejado, con alguien al lado.
> Regla de seguridad: si se pierde el seguimiento o no hay suelo confirmado, las gafas muestran **negro**. Nunca se dibujan líneas inventadas.

## Qué es

La persona se pone las gafas, mira al suelo y ve líneas transversales que se quedan quietas en el piso mientras camina. Sirven de referencia visual para dar el paso; el metrónomo añade una referencia de ritmo.

```mermaid
flowchart LR
    P(["Persona"]) -->|mira y camina| G["Gafas VITURE<br/>Luma Ultra"]
    G -->|IMU y cámaras| B["Arduino UNO Q<br/>o Mac"]
    B -->|líneas verdes| G
    B -->|metrónomo, música y voz| G
    T["App del teléfono"] -->|iniciar y detener por BLE| B
    B -->|duración y pasos| T
```

Hay dos plataformas, cada una con su propia versión:

| | Arduino UNO Q | macOS |
|---|---|---|
| Para qué | Prototipo portátil, sin computador | Desarrollo y referencia |
| Seguimiento | ANDA VIO Lite, propio | Carina, del SDK de VITURE |
| Se maneja con | App del teléfono, o el Mac por SSH | Terminal |
| Lanzador | `scripts/anda-app`, `scripts/anda-presentar`, `scripts/anda-lab` | `scripts/anda-v036` |

## Cómo funciona

### En el Arduino UNO Q

```mermaid
flowchart TB
    subgraph Gafas["Gafas VITURE"]
        IMU["IMU"]
        CAM["Cámaras estéreo"]
        OLED["Pantallas"]
        ALT["Altavoces"]
    end
    subgraph Placa["Arduino UNO Q · Linux ARM64"]
        VIO["ANDA VIO Lite<br/>research/anda_vio"]
        NAT["App nativa, C++ y GLES2<br/>native/anda_linux_ar"]
        NUC["Núcleo de líneas, Python<br/>src/anda_ar_v03"]
        SRV["Servicio ANDA<br/>tools/anda_servicio"]
        AUD["Metrónomo, música y voz<br/>tools/musica_ble"]
    end
    TEL["App del teléfono"]
    IMU --> NAT
    CAM --> NAT
    NAT <-->|datos y pose| VIO
    NAT -->|"pose · UDP 50051"| NUC
    NUC -->|"líneas · UDP 50052"| NAT
    NAT --> OLED
    SRV -->|arranca y vigila| NAT
    SRV --> NUC
    SRV --> AUD
    AUD --> ALT
    TEL <-->|BLE| SRV
```

### En macOS

```mermaid
flowchart LR
    V["Gafas VITURE<br/>SDK Carina"] -->|pose e IMU| N["App nativa Cocoa<br/>native/anda_mac_ar"]
    N -->|"pose · UDP 50051"| R["Nodo ROS 2<br/>src/anda_ar_v03"]
    N -->|"RGB · TCP 50053"| R
    R -->|"líneas · UDP 50052"| N
    N -->|60 Hz| V
    R --> D["Visor de desarrollo"]
```

### Cuándo se ven las líneas

```mermaid
stateDiagram-v2
    [*] --> Preparando
    Preparando --> Anclando: gafas puestas y hay pose
    Anclando --> Caminando: de pie, quieto, mirando al suelo
    Caminando --> Negro: se pierde el seguimiento
    Negro --> Caminando: vuelve una pose fiable
    Caminando --> Guardando: detener
    Negro --> Guardando: detener
    Guardando --> [*]
```

## Empezar

```bash
git clone https://github.com/Miguellunab/ANDA-ROS-AR.git
cd ANDA-ROS-AR
```

Los modelos y el SDK de VITURE no están en el repositorio. Qué hace falta y dónde se consigue: [docs/CONTINUAR.md](docs/CONTINUAR.md).

**UNO Q, desde el Mac** (la placa responde a `ssh anda-unoq`):

```bash
scripts/anda-app instalar          # instala el servicio que obedece al teléfono
scripts/anda-app reiniciar
scripts/anda-presentar revisar     # comprueba placa, gafas y sonido
scripts/anda-presentar 2d 165      # líneas en 2D para una persona de 165 cm
```

**macOS** (Apple Silicon, entorno pixi/ROS 2 y gafas conectadas):

```bash
git switch --detach macos-v0.3.6-rc.1
scripts/anda-v036 build
scripts/anda-v036 test                             # no necesita gafas
scripts/anda-v036 record --audio --estatura 1.70
scripts/anda-v036 stop
```

## Versiones

| Tag | Plataforma | Estado |
|---|---|---|
| [`unoq-v0.3.0-preview`](docs/releases/unoq-v0.3.0-preview.md) | Arduino UNO Q | Cierre del prototipo, diciembre de 2026 |
| [`macos-v0.3.6-rc.1`](docs/releases/macos-v0.3.6-rc.1.md) | macOS | Candidata estable |
| [`unoq-v0.1.0-preview`](docs/releases/unoq-v0.1.0-preview.md) | Arduino UNO Q | Histórica, portada desde macOS v0.3.3 |

Descargas en [Releases](https://github.com/Miguellunab/ANDA-ROS-AR/releases). Lo anterior se recupera por commit: [docs/ARCHIVE.md](docs/ARCHIVE.md).

## Ramas

```mermaid
flowchart LR
    A["agent/agente/tarea<br/>temporal"] --> LG["lab/guidance"]
    A --> LS["lab/sensing-calibration"]
    A --> LP["lab/perception"]
    A --> PH["platform/hardware"]
    LG --> D["develop"]
    LS --> D
    PH --> D
    LP -.->|histórica, sin integrar| D
    D -->|release| M["main + tag"]
```

El trabajo nuevo sale de `develop`. Reglas completas en [docs/BRANCHING.md](docs/BRANCHING.md).

## Mapa del código

| Carpeta | Contenido |
|---|---|
| `src/anda_ar_v03/` | Núcleo actual: suelo, líneas, rumbo, marcha, salud del seguimiento |
| `native/anda_linux_ar/` | App de las gafas en el UNO Q |
| `native/anda_mac_ar/` | App de las gafas en macOS y metrónomo CoreAudio |
| `research/anda_vio/` | ANDA VIO, el seguimiento propio |
| `tools/anda_servicio/`, `tools/musica_ble/` | Servicio BLE, metrónomo, música y voz |
| `tools/anda_sbs/` | Imagen distinta por ojo (3D) y calibrador |
| `config/` | Perfiles por versión; lo no medido lleva `calibrated: false` |
| `scripts/` | Lanzadores |
| `src/anda_ar_{camera,pose,perception,floor,…}/` | Generación v0.1–v0.2: Linux, ArUco e IA |

## Documentación

| Quiero… | Leer |
|---|---|
| **Tomar el proyecto** | [docs/CONTINUAR.md](docs/CONTINUAR.md) |
| Conectar la app del teléfono | [docs/ANDA_SERVICIO.md](docs/ANDA_SERVICIO.md) |
| Hacer una demostración | [docs/ANDA_PRESENTAR.md](docs/ANDA_PRESENTAR.md) |
| Hacer pruebas con personas | [docs/ANDA_PRUEBAS_OFICINA.md](docs/ANDA_PRUEBAS_OFICINA.md) |
| Ver qué se investigó | [docs/RESEARCH.md](docs/RESEARCH.md) |
| Conocer la historia | [docs/PROJECT_HISTORY.md](docs/PROJECT_HISTORY.md) · [CHANGELOG.md](CHANGELOG.md) |
| Trabajar con agentes | [AGENTS.md](AGENTS.md) |
| Ver todo | [docs/README.md](docs/README.md) |
