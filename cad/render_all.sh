#!/bin/sh
# Перегенерувати модель і всі рендери: sh cad/render_all.sh
set -e
python3 cad/yakir.py out
R="python3 cad/render.py out"
mkdir -p render
$R exp render/exploded_puck.png --filter 0,17 --az -35 --el 18 --labels puck --pan=-0.2,0
$R exp render/exploded_obd.png --filter 10,11,12,13,14,15_strain_relief_obd --az 50 --el 22 --zoom 0.95 --labels obd --pan=-0.22,0
$R asm render/hero.png --az -38 --el 26 --zoom 1.45 --pan=0.02,0.03
$R asm render/section.png --filter 0,17 --clip 1.0 --az -8 --el 12 --zoom 1.6
$R asm render/mount_bottom.png --filter 01,07,08,17 --az 25 --el -35 --zoom 1.3
$R asm render/top.png --filter 02,05,06 --az 0 --el 89.5 --zoom 1.3
