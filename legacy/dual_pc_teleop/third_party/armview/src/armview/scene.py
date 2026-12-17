"""把 MJCF 导出成前端能吃的 JSON（body / geom / 网格顶点）。

JSON 在首次请求时生成并缓存，所以换模型后不用再手工跑导出脚本；
`armview-scene` 仍保留，用于离线检查或生成静态文件。
"""

from __future__ import annotations

import base64
import json
from pathlib import Path

import numpy as np

from .model import default_model


def _geom_names(mujoco) -> dict[int, str]:
    return {
        int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
        int(mujoco.mjtGeom.mjGEOM_BOX): "box",
        int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
        int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
        int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
        int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
    }


def _b64(arr: np.ndarray) -> str:
    return base64.b64encode(arr.tobytes()).decode("ascii")


def export(model_path: Path | str | None = None) -> dict:
    """导出场景描述；`nq`/`nu` 等字段供前端展示和自检。"""
    import mujoco

    path = Path(model_path) if model_path else default_model()
    model = mujoco.MjModel.from_xml_path(str(path))
    geom_names = _geom_names(mujoco)
    bodies = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or f"body{b}"
              for b in range(model.nbody)]

    geoms, cache = [], {}
    for g in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        gtype = geom_names.get(int(model.geom_type[g]), "other")
        if gtype not in ("mesh", "box", "sphere", "cylinder", "capsule", "plane"):
            continue
        buf = {}
        if gtype == "mesh":
            mid = int(model.geom_dataid[g])
            if mid not in cache:
                va, vn = int(model.mesh_vertadr[mid]), int(model.mesh_vertnum[mid])
                fa, fn = int(model.mesh_faceadr[mid]), int(model.mesh_facenum[mid])
                verts = np.ascontiguousarray(model.mesh_vert[va:va + vn].astype(np.float32))
                faces = np.ascontiguousarray(model.mesh_face[fa:fa + fn].astype(np.uint32))
                cache[mid] = dict(v=_b64(verts), f=_b64(faces), nv=int(vn), nf=int(fn))
            buf = cache[mid]
        geoms.append(dict(
            body=int(model.geom_bodyid[g]),
            name=name,
            type=gtype,
            pos=[float(x) for x in model.geom_pos[g]],
            quat=[float(x) for x in model.geom_quat[g]],
            size=[float(x) for x in model.geom_size[g]],
            rgba=[float(x) for x in model.geom_rgba[g]],
            **buf,
        ))

    return dict(
        scene="rm27_arm",
        nbody=len(bodies),
        bodies=bodies,
        geoms=geoms,
        nq=int(model.nq),
        nu=int(model.nu),
        actuator_names=[mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a) or f"act{a}"
                        for a in range(model.nu)],
        camera=dict(lookat=[0.20, 0.00, 0.30], distance=1.15, azimuth=135.0, elevation=-12.0),
    )


def export_json(model_path: Path | str | None = None) -> bytes:
    """给 HTTP 端点用：返回 UTF-8 字节。"""
    return json.dumps(export(model_path)).encode("utf-8")


def main(argv=None) -> int:
    import argparse

    ap = argparse.ArgumentParser(prog="armview-scene", description="把 MJCF 导出成 scene.json")
    ap.add_argument("--model", default=None, help="MJCF 路径（默认 armview 自带模型）")
    ap.add_argument("--out", default="scene.json", help="输出文件（默认 scene.json）")
    args = ap.parse_args(argv)

    data = export(args.model)
    out = Path(args.out)
    out.write_text(json.dumps(data), encoding="utf-8")
    ntri = sum(g.get("nf", 0) for g in data["geoms"])
    print(f"导出 {out}")
    print(f"  body {data['nbody']}  geom {len(data['geoms'])}  三角面 {ntri}")
    print(f"  大小 {out.stat().st_size / 1024 / 1024:.2f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
