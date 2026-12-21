"""Comparación local de tres timbres y una pista del dispositivo."""

import os, sys, signal, time, subprocess as sp, mmap
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from barras import drm, Crtc, Mode, c, u32, u64, ref, check, stop


def main():
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, stop)
    if (
        sp.call(
            ["pgrep", "-x", "anda_ar_linux|anda_viture_hw|anda_engine|modetest|aplay"]
        )
        == 0
    ):
        sys.exit("Placa ocupada")
    solo = "--ritmos" in sys.argv
    dp = Path("/sys/class/drm/card0-DP-1")
    if b"VITURE" not in (dp / "edid").read_bytes():
        sys.exit("Conecta las VITURE")
    connector = u32(int((dp / "connector_id").read_text()))
    enc = sp.check_output(["modetest", "-M", "msm", "-e"], text=True)
    (crtc,) = [
        int(s.split()[1])
        for s in enc.splitlines()
        if "DSI" in s and s.split()[0].isdigit()
    ]
    fd = os.open("/dev/dri/card0", os.O_RDWR)
    if drm.drmIsMaster(fd) != 1:
        sys.exit("DRM ocupado")
    drm.drmModeGetCrtc.restype = c.POINTER(Crtc)
    old = drm.drmModeGetCrtc(fd, crtc).contents
    if not old.valid or (old.w, old.h) != (1920, 1080) or old.mode.clock != 148500:
        sys.exit("Se requiere el modo base 1080p60")
    m = Mode.from_buffer_copy(old.mode)
    m.timing[1:3] = (2008, 2052)
    m.flags = m.kind = 0
    m.name = b"custom1920x1080"
    h, pitch, size, fb, offset = u32(), u32(), u64(), u32(), u64()
    check(
        drm.drmModeCreateDumbBuffer(
            fd, 1920, 1080, 32, 0, ref(h), ref(pitch), ref(size)
        )
    )
    check(drm.drmModeAddFB(fd, 1920, 1080, 24, 32, pitch, h, ref(fb)))
    check(drm.drmModeMapDumbBuffer(fd, h, ref(offset)))
    mem = mmap.mmap(fd, size.value, offset=offset.value)

    def show(id, title, detail):
        img = Image.new("RGB", (1920, 1080), "black")
        d = ImageDraw.Draw(img)
        for y, txt, sz, col in [
            (332, id, 82, "#66d6bb"),
            (506, title, 110, "#e8efec"),
            (663, detail, 40, "#a2afbc"),
        ]:
            d.text(
                (960, y),
                txt,
                font=ImageFont.truetype("DejaVuSans-Bold.ttf", sz),
                anchor="mm",
                fill=col,
            )
        mem[: 1080 * pitch.value] = img.tobytes("raw", "BGRX", pitch.value)

    try:
        show("ANDA", "Escucha", "24 bits   /   48 kHz")
        check(drm.drmModeSetCrtc(fd, crtc, fb, 0, 0, ref(connector), 1, ref(m)))
        time.sleep(2)
        for key, name in zip("ABC", ["madera", "gota", "pulso"]):
            show(key, name.capitalize(), "100 pulsos por minuto")
            sp.run(
                [
                    sys.executable,
                    "anda_audio.py",
                    "metro",
                    "--style",
                    name,
                    "--seconds",
                    "7.2",
                ],
                check=True,
            )
            time.sleep(0.35)
        song = Path.home() / "ANDA/Canciones/jazz/4/4 JAZZ 100.mp3"
        if not solo and song.is_file():
            show("D", "Jazz", "Pista de ANDA")
            sp.run(
                [
                    sys.executable,
                    "anda_audio.py",
                    "archivo",
                    "--file",
                    str(song),
                    "--level",
                    os.getenv("ANDA_MUSICA", "0.56"),
                    "--seconds",
                    "13",
                ],
                check=True,
            )
    finally:
        os.close(fd)


if __name__ == "__main__":
    os.chdir(Path(__file__).resolve().parent)
    main()
