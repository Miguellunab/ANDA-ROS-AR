"""Mensajes entre la app y la placa (BLE), versión lite. Explicados en docs/ANDA_SERVICIO.md. Caben en 20 bytes: no dependen del MTU."""
import re
import struct

SERVICIO_UUID = "a17d0001-5c1e-4b7a-9d52-0e6f3a2b7c10"
ORDEN_UUID = "a17d0002-5c1e-4b7a-9d52-0e6f3a2b7c10"     # la app escribe
ESTADO_UUID = "a17d0003-5c1e-4b7a-9d52-0e6f3a2b7c10"    # la app lee y recibe avisos
ANUNCIO_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"     # el de la música: es el que busca la app

# Los códigos 0x01-0x04, 0x10 y 0x11 son de la música en el servicio BLE anterior: no se reutilizan.
INICIAR, PARAR, RECENTRAR, ESTADO = 0x20, 0x21, 0x22, 0x23
ORDENES = {INICIAR: "INICIAR", PARAR: "PARAR", RECENTRAR: "RECENTRAR", ESTADO: "ESTADO"}
T_ESTADO = 0x81

ESTADOS = ("PREPARANDO", "LISTO", "INICIANDO", "ANCLANDO", "CAMINANDO", "GUARDANDO")
PREPARANDO, LISTO, INICIANDO, ANCLANDO, CAMINANDO, GUARDANDO = range(6)

# 1 y 9 ya no salen en el estado; conservan su número para no mover los demás.
RESULTADOS = ("OK", "YA_ESTABA", "SIN_GAFAS", "GAFAS_OCUPADAS", "DATOS_NO_VALIDOS", "AHORA_NO", "SIN_ESPACIO",
              "FALLO_INTERNO", "ANDA_SE_CERRO", "NO_ANCLO", "SIN_RESUMEN", "ORDEN_DESCONOCIDA")
(OK, YA_ESTABA, SIN_GAFAS, GAFAS_OCUPADAS, DATOS_NO_VALIDOS, AHORA_NO, SIN_ESPACIO, FALLO_INTERNO, ANDA_SE_CERRO, NO_ANCLO,
 SIN_RESUMEN, ORDEN_DESCONOCIDA) = range(12)

_ESTADO = struct.Struct("<BBBHHH")


def iniciar(estatura_cm, perfil=""):
    """La app manda solo la estatura; el perfil es opcional (anda-app)."""
    return bytes((INICIAR, estatura_cm)) + perfil.encode("ascii")


def leer_iniciar(datos):
    """(estatura_cm, perfil) o None si algo no vale."""
    if not 1 <= len(datos) <= 13:
        return None
    perfil = datos[1:].decode("ascii", "replace")
    if not (120 <= datos[0] <= 220 and re.fullmatch(r"[A-Za-z0-9]{0,12}", perfil)):
        return None
    return datos[0], perfil


def estado(estado, error=0, sesion=0, duracion=0, pasos=0):
    tope = lambda v: max(0, min(65535, int(v)))
    return _ESTADO.pack(T_ESTADO, estado, error, sesion & 0xFFFF, tope(duracion), tope(pasos))


def leer(trama):
    """Trama de la placa -> dict. Los bytes de más se ignoran: serían campos nuevos."""
    if trama[:1] != bytes((T_ESTADO,)) or len(trama) < _ESTADO.size:
        raise ValueError(f"trama desconocida: {trama.hex(' ')}")
    _, e, err, ses, dur, pasos = _ESTADO.unpack(trama[:_ESTADO.size])
    return {"estado": ESTADOS[e], "error": RESULTADOS[err], "sesion": ses, "duracion_s": dur, "pasos": pasos}
