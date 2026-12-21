"""Servicio GATT propio de ANDA sobre BlueZ. Convive con anda-ble-gatt: otro UUID, misma conexión y mismo nombre «ANDA».

Si Bluetooth se apaga o bluetoothd se reinicia, se vuelve a registrar solo; la sesión en marcha no se entera.
"""
import dbus
import dbus.service
from gi.repository import GLib

from pantalla import Visible
import protocolo as P

BLUEZ, PROPS, OBJECTS = "org.bluez", "org.freedesktop.DBus.Properties", "org.freedesktop.DBus.ObjectManager"
GATT_MANAGER, ADAPTER, DEVICE = "org.bluez.GattManager1", "org.bluez.Adapter1", "org.bluez.Device1"
ADV_MANAGER, ADV = "org.bluez.LEAdvertisingManager1", "org.bluez.LEAdvertisement1"
SERVICE, CHAR = "org.bluez.GattService1", "org.bluez.GattCharacteristic1"
RAIZ = "/org/anda/app"


def _bytes(trama):
    return dbus.Array([dbus.Byte(b) for b in trama], signature="y")


def _origen(opciones):
    return str(opciones.get("device", "?")).rsplit("/", 1)[-1].replace("dev_", "").replace("_", ":")


class _Objeto(dbus.service.Object):
    def __init__(self, bus, ruta, interfaz, propiedades):
        super().__init__(bus, ruta)
        self.ruta, self.interfaz, self.propiedades = ruta, interfaz, propiedades

    @dbus.service.method(PROPS, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interfaz):
        return self.propiedades if interfaz == self.interfaz else {}

    @dbus.service.method(PROPS, in_signature="ss", out_signature="v")
    def Get(self, interfaz, nombre):
        return self.propiedades[nombre]

    @dbus.service.signal(PROPS, signature="sa{sv}as")
    def PropertiesChanged(self, interfaz, cambiadas, invalidadas):
        pass


class _Orden(_Objeto):
    def __init__(self, bus, servicio, al_recibir):
        super().__init__(bus, RAIZ + "/s0/orden", CHAR, {"UUID": P.ORDEN_UUID, "Service": dbus.ObjectPath(servicio),
                                                         "Flags": dbus.Array(["write", "write-without-response"], signature="s")})
        self.al_recibir = al_recibir

    @dbus.service.method(CHAR, in_signature="aya{sv}", out_signature="")
    def WriteValue(self, valor, opciones):
        self.al_recibir(bytes(valor), _origen(opciones))


class _Estado(_Objeto):
    def __init__(self, bus, servicio, leer):
        super().__init__(bus, RAIZ + "/s0/estado", CHAR, {"UUID": P.ESTADO_UUID, "Service": dbus.ObjectPath(servicio),
                                                          "Flags": dbus.Array(["read", "notify"], signature="s")})
        self.leer, self.avisando = leer, False

    @dbus.service.method(CHAR, in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, opciones):
        return _bytes(self.leer()[int(opciones.get("offset", 0)):])

    @dbus.service.method(CHAR)
    def StartNotify(self):
        self.avisando = True
        self.enviar(self.leer())

    @dbus.service.method(CHAR)
    def StopNotify(self):
        self.avisando = False

    def enviar(self, trama):
        if self.avisando:
            self.PropertiesChanged(CHAR, {"Value": _bytes(trama)}, [])


class _Anuncio(_Objeto):
    """El mismo anuncio que anda-ble-gatt (nombre y UUID que busca la app) pero cada ~0,1 s: el suyo, al ritmo normal de BlueZ, dejaba
    al teléfono 4-5 s sin oír nada (medido el 18-dic)."""

    def __init__(self, bus, al_soltar):
        super().__init__(bus, RAIZ + "/anuncio", ADV, {
            "Type": "peripheral", "LocalName": "ANDA", "ServiceUUIDs": dbus.Array([P.ANUNCIO_UUID], signature="s"),
            "MinInterval": dbus.UInt32(100), "MaxInterval": dbus.UInt32(150)})
        self.al_soltar = al_soltar

    @dbus.service.method(ADV)
    def Release(self):
        self.al_soltar()


class Ble(dbus.service.Object):
    def __init__(self, bus, al_recibir, leer_estado, log):
        super().__init__(bus, RAIZ)
        self.bus, self.log = bus, log
        ruta = RAIZ + "/s0"
        self.servicio = _Objeto(bus, ruta, SERVICE, {"UUID": P.SERVICIO_UUID, "Primary": dbus.Boolean(True)})
        self.estado = _Estado(bus, ruta, leer_estado)

        def recibir(trama, origen):
            self.estado.enviar(al_recibir(trama, origen))
        self.orden = _Orden(bus, ruta, recibir)
        self.anuncio = _Anuncio(bus, self._sin_anuncio)
        self.registrado = self.pidiendo = self.anunciando = False
        self.conectados = set()
        self.visible = Visible()
        bus.add_signal_receiver(self._cambio, "PropertiesChanged", PROPS, bus_name=BLUEZ, path_keyword="path")
        bus.watch_name_owner(BLUEZ, self._duenio)
        GLib.timeout_add_seconds(3, self._revisar)

    @dbus.service.method(OBJECTS, out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        return {o.ruta: {o.interfaz: o.propiedades} for o in (self.servicio, self.orden, self.estado)}

    def enviar(self, trama):
        self.estado.enviar(trama)

    def _duenio(self, nombre):
        self.registrado = self.pidiendo = self.anunciando = self.estado.avisando = False
        self.visible.poner(encendido=False, registrado=False)
        if nombre:
            self._revisar()
        else:
            self.conectados.clear()
            self.log("[BLE] Bluetooth caído; ANDA sigue y espera a que vuelva")

    def _cambio(self, interfaz, cambiadas, _inv, path=None):
        if interfaz == ADAPTER and "Powered" in cambiadas:
            self.log(f"[BLE] adaptador {'encendido' if cambiadas['Powered'] else 'apagado'}")
            self.visible.poner(encendido=cambiadas["Powered"])
            if cambiadas["Powered"]:
                self._revisar(renovar=True)
        elif interfaz == DEVICE and "Connected" in cambiadas:
            (self.conectados.add if cambiadas["Connected"] else self.conectados.discard)(str(path))
            self.log(f"[BLE] {_origen({'device': path})} {'conectado' if cambiadas['Connected'] else 'desconectado'}")

    def _sin_anuncio(self):
        self.anunciando = False
        self.visible.poner(anuncio=False)
        self.log("[BLE] BlueZ retiró el anuncio; se repone")

    def _revisar(self, renovar=False):
        """Red de seguridad cada 3 s: si no está registrado, lo intenta."""
        if self.pidiendo or (self.registrado and self.anunciando and not renovar):
            return True
        try:
            objetos = dbus.Interface(self.bus.get_object(BLUEZ, "/"), OBJECTS).GetManagedObjects()
            self.conectados = {str(r) for r, i in objetos.items() if i.get(DEVICE, {}).get("Connected")}
            ruta = next(r for r, i in objetos.items() if GATT_MANAGER in i and i.get(ADAPTER, {}).get("Powered"))
            hci = self.bus.get_object(BLUEZ, ruta)
            gestor, anuncios = dbus.Interface(hci, GATT_MANAGER), dbus.Interface(hci, ADV_MANAGER)
            self.visible.poner(encendido=True)
            if renovar:
                for baja, objeto in ((gestor.UnregisterApplication, RAIZ), (anuncios.UnregisterAdvertisement, self.anuncio.ruta)):
                    try:
                        baja(dbus.ObjectPath(objeto))
                    except dbus.DBusException:
                        pass
                self.registrado = self.anunciando = False
                self.visible.poner(registrado=False, anuncio=False)

            def listo():
                self.registrado, self.pidiendo = True, False
                self.visible.poner(registrado=True)
                self.log("[BLE] servicio ANDA registrado")
                anunciar()

            def anunciar():
                def ok():
                    self.anunciando, self.pidiendo = True, False
                    self.visible.poner(anuncio=True)
                    self.log("[BLE] anunciando ANDA")
                self.pidiendo = True
                anuncios.RegisterAdvertisement(dbus.ObjectPath(self.anuncio.ruta), {}, reply_handler=ok, error_handler=error)

            def error(e):
                self.pidiendo = False
                self.log(f"[BLE] no se pudo registrar: {e}")
            self.pidiendo = True
            if self.registrado:
                anunciar()
                return True
            gestor.RegisterApplication(dbus.ObjectPath(RAIZ), {}, reply_handler=listo, error_handler=error)
        except (dbus.DBusException, StopIteration):
            self.pidiendo = False
        return True
