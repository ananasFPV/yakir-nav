"""Збирає кольорові GLB (зібрана і розібрана збірки) для веб-переглядача."""
import trimesh, json, sys, numpy as np
OUT = sys.argv[1]
meta = json.load(open(f"{OUT}/parts.json"))
COL = {"shell": (44,49,59), "pcb": (12,92,52), "pcbdark": (30,30,30), "pcbblue": (20,50,128), "metal": (205,207,210),
 "chip": (24,24,26), "white": (237,237,230), "tan": (184,140,90), "ceramic": (214,204,178), "silver": (224,224,230),
 "tpu": (250,133,15), "clear": (180,225,255), "mount": (128,138,153), "steel": (158,163,170), "brass": (219,168,64),
 "black": (20,20,23), "cable": (16,16,18)}
for mode in ("asm", "exp"):
    sc = trimesh.Scene()
    for name, m in meta.items():
        if mode == "exp" and name.startswith("16_cable"): continue
        mesh = trimesh.load(f"{OUT}/stl_parts/{name}{'__exp' if mode=='exp' else ''}.stl")
        mesh.merge_vertices()
        c = COL[m["color"]]
        metal = m["color"] in ("metal", "steel", "brass", "silver")
        mat = trimesh.visual.material.PBRMaterial(baseColorFactor=[c[0]/255, c[1]/255, c[2]/255, 0.6 if m["color"]=="clear" else 1.0],
              metallicFactor=0.8 if metal else 0.0, roughnessFactor=0.35 if metal else 0.6, alphaMode="BLEND" if m["color"]=="clear" else "OPAQUE")
        mesh.visual = trimesh.visual.TextureVisuals(material=mat)
        # Z-вгору -> Y-вгору для glTF, мм -> м
        mesh.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2, [1,0,0]))
        mesh.apply_scale(0.001)
        sc.add_geometry(mesh, node_name=name, geom_name=name)
    sc.export(f"{OUT}/yakir_{mode}.glb")
print("ok")
