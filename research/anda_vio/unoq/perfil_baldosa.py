"""Perfil experimental Luma01. Conservar siempre el YAML original."""
import re
import shutil
import sys
from pathlib import Path

src, dst = map(Path, sys.argv[1:])
dst.mkdir(exist_ok=False)
for name in ['estimator_config.yaml', 'kalibr_imu_chain.yaml']:
    shutil.copyfile(src/name, dst/name)
chain = 'kalibr_imucam_chain.yaml'
text = (src/chain).read_text()
assert '0.0695]' in text and '-0.06866715725]' in text
text, n = re.subn(r'(?m)^(    - \[[^,]+,[^,]+,[^,]+, )(-?0\.\d+)\]$',
                  lambda m: m[1]+format(float(m[2])*.82, '.11g')+']', text)
assert n == 6
(dst/chain).write_text(text.replace('%YAML:1.0', '%YAML:1.0\n# Luma01: base efectiva x0.82 por baldosa, NO es medición física de fábrica.'))
