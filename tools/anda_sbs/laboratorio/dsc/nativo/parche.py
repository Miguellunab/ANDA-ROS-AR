"""Genera una copia modificada del host de la revisión de Arduino verificada."""
from pathlib import Path
from hashlib import sha256
import sys
import shutil

dest = Path(sys.argv[1]) / "dsi"
src = dest / "dsi_host.c"
data = src.read_bytes()
if sha256(data).hexdigest() != "1cff207074fceea6b14617803ff05e60fa447a327f00b4ad6dfa71958a1ceefc":
    raise SystemExit("Se requiere el dsi_host.c original de f56a3e0c99c6")
s = data.decode()
def change(old, new):
    global s
    if s.count(old) != 1:
        raise RuntimeError(old)
    s = s.replace(old, new)
change("\tu32 dma_cmd_ctrl_restore;", "\tu32 dma_cmd_ctrl_restore;\n\tu32 anda_expected, anda_saved;")
change("int msm_dsi_host_power_on(", '#include "anda_host.h"\n\nint msm_dsi_host_power_on(')
change("\tdsi_timing_setup(msm_host, is_bonded_dsi);",
       "\tdsi_timing_setup(msm_host, is_bonded_dsi);\n\tanda_prepare(msm_host, is_bonded_dsi);")
change("\tdsi_ctrl_enable(msm_host, phy_shared_timings, phy);", """\tdsi_ctrl_enable(msm_host, phy_shared_timings, phy);
	ret = anda_verify(msm_host);
	if (ret) {
		dsi_ctrl_disable(msm_host);
		anda_restore(msm_host);
		pinctrl_pm_select_sleep_state(&msm_host->pdev->dev);
		goto fail_disable_clk;
	}""")
change("\tdsi_ctrl_disable(msm_host);\n\n\tpinctrl_pm_select_sleep_state",
       "\tdsi_ctrl_disable(msm_host);\n\tanda_restore(msm_host);\n\n\tpinctrl_pm_select_sleep_state")
for h in ("anda_dsi.h","anda_host.h"):
    shutil.copyfile(Path(__file__).with_name(h), dest/h)
src.write_text(s)
