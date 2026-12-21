"""Validación local de las cargas útiles. No accede a dispositivos."""
from hashlib import sha256
from pathlib import Path
import sys

FILES = {
    3: ("ojos.dsc", "5b8a8314faa0bf1f14227736f2c72bfcac2f43ccc68dc1941482c2e9238e08b6"),
    2: ("doce.dsc", "2f653828f2f412598001d38670ade1bcc42f2dc44ee6e57ea085b9015202663e"),
}


def control(ratio, packets):
    if ratio not in FILES or packets not in (1, 2):
        raise ValueError("Combinación no permitida")
    wc = 3840 * 3 // ratio // packets
    return (wc << 16) | 0x0b01 | ((packets - 1) << 6)


def frame(folder, ratio):
    name, digest = FILES[ratio]
    raw = (Path(folder) / name).read_bytes()
    pps, data = raw[4:132], raw[132:]
    prefix = bytes.fromhex("11000089108004380f00000807800780" if ratio == 3
                           else "1100008910c004380f00000807800b40")
    if (raw[:4] != b"DSCF" or not pps.startswith(prefix)
            or len(data) != 1080 * 2 * int.from_bytes(pps[14:16], "big")
            or sha256(raw).hexdigest() != digest):
        raise ValueError(f"Patrón DSC sin validar en {name}")
    return pps, data


def simulate(folder):
    for ratio in FILES:
        pps, data = frame(folder, ratio)
        chunk = int.from_bytes(pps[14:16], "big")
        fb = bytearray(len(data) // 3 * 4)
        for channel in range(3):
            fb[2-channel::4] = data[channel::3]
        rgb = bytearray(len(data))
        for channel in range(3):
            rgb[channel::3] = fb[2-channel::4]
        for packets in (2, 1):
            reg = control(ratio, packets)
            wc = reg >> 16
            pieces = [rgb[i:i+wc] for i in range(0, len(rgb), wc)]
            if (wc * packets != 2 * chunk or len(pieces) != packets * 1080
                    or b"".join(pieces) != data):
                raise RuntimeError("Error de reconstrucción")
            print(f"{ratio}{packets} 0x{reg:08x} WC={wc} bytes={len(data)} OK")


if __name__ == "__main__":
    simulate(sys.argv[1])
