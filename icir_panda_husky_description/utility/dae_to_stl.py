#!/usr/bin/env python3
"""COLLADA(.dae) -> 바이너리 STL 변환기.

왜 필요한가: MuJoCo는 메시로 STL/OBJ/MSH만 읽는다. realsense2_description이 주는
D435 모델은 d435.dae 하나뿐이라(D415/D455는 STL이 있다) 그대로는 씬에 못 올린다.
trimesh나 assimp를 새로 깔지 않으려고 필요한 부분만 직접 판다.

다루는 것: <triangles> 프리미티브, 노드의 <matrix> 변환, <unit meter=...> 스케일.
안 다루는 것: polylist/polygons, 스키닝, 텍스처 좌표 - 지금 파일에 없다. 없는 걸
만나면 조용히 건너뛰지 않고 예외를 던진다.

    python3 dae_to_stl.py 입력.dae 출력.stl [정점병합_mm]

정점 병합: MuJoCo의 STL 디코더는 20만 면을 넘기면 거부한다. D435 본체 하나가
200,489개라 그대로는 못 올린다. 좌표를 격자에 반올림해 같은 칸의 정점을 합치고
납작해진 삼각형을 버리면, 90mm짜리 부품에서 0.3mm 격자로도 눈에 띄는 차이 없이
수가 크게 준다.
"""
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np


def _tag(root, name):
    return f"{{{root.tag.split('}')[0].strip('{')}}}{name}"


def _float_array(root, geom, source_id):
    for src in geom.iter(_tag(root, 'source')):
        if src.get('id') != source_id:
            continue
        arr = src.find(_tag(root, 'float_array'))
        return np.fromstring(arr.text, sep=' ').reshape(-1, 3)
    raise KeyError(f'source {source_id} 없음')


def _positions(root, geom):
    """geometry의 VERTEX 입력이 가리키는 좌표 배열."""
    verts = geom.find(_tag(root, 'mesh')).find(_tag(root, 'vertices'))
    for inp in verts.findall(_tag(root, 'input')):
        if inp.get('semantic') == 'POSITION':
            return _float_array(root, geom, inp.get('source').lstrip('#'))
    raise KeyError('POSITION 입력 없음')


def _triangles(root, geom):
    """(삼각형, 3) 정점 인덱스."""
    out = []
    mesh = geom.find(_tag(root, 'mesh'))
    if mesh.find(_tag(root, 'polylist')) is not None or mesh.find(_tag(root, 'polygons')) is not None:
        raise NotImplementedError('polylist/polygons는 아직 안 다룬다')
    for tri in mesh.findall(_tag(root, 'triangles')):
        inputs = tri.findall(_tag(root, 'input'))
        stride = max(int(i.get('offset', 0)) for i in inputs) + 1
        offset = next(int(i.get('offset', 0)) for i in inputs if i.get('semantic') == 'VERTEX')
        idx = np.fromstring(tri.find(_tag(root, 'p')).text, sep=' ', dtype=np.int64)
        out.append(idx.reshape(-1, stride)[:, offset].reshape(-1, 3))
    return np.concatenate(out) if out else np.zeros((0, 3), dtype=np.int64)


def _node_transforms(root):
    """geometry id -> 4x4 변환. 부모 노드의 <matrix>를 곱해 내려간다."""
    out = {}

    def walk(node, parent):
        here = parent
        for mat in node.findall(_tag(root, 'matrix')):
            here = here @ np.fromstring(mat.text, sep=' ').reshape(4, 4)
        for inst in node.findall(_tag(root, 'instance_geometry')):
            out.setdefault(inst.get('url').lstrip('#'), []).append(here)
        for child in node.findall(_tag(root, 'node')):
            walk(child, here)

    for scene in root.iter(_tag(root, 'visual_scene')):
        for node in scene.findall(_tag(root, 'node')):
            walk(node, np.eye(4))
    return out


def weld(tris, eps_mm):
    """정점을 eps 격자에 반올림해 합치고, 면적이 사라진 삼각형을 버린다."""
    eps = eps_mm / 1000.0
    quantized = np.round(tris.reshape(-1, 3) / eps).astype(np.int64)
    _, inverse = np.unique(quantized, axis=0, return_inverse=True)
    idx = inverse.reshape(-1, 3)
    keep = (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
    return (quantized.astype(np.float64) * eps).reshape(-1, 3, 3)[keep]


def convert(dae_path, stl_path, weld_mm=None):
    root = ET.parse(dae_path).getroot()
    unit = root.find(f".//{_tag(root, 'unit')}")
    scale = float(unit.get('meter', 1.0)) if unit is not None else 1.0
    placements = _node_transforms(root)

    tris = []
    for geom in root.iter(_tag(root, 'geometry')):
        pos = _positions(root, geom) * scale
        idx = _triangles(root, geom)
        if len(idx) == 0:
            continue
        for T in placements.get(geom.get('id'), [np.eye(4)]):
            p = pos @ T[:3, :3].T + T[:3, 3]
            tris.append(p[idx])
    tris = np.concatenate(tris)
    if weld_mm:
        before = len(tris)
        tris = weld(tris, weld_mm)
        print(f'정점 병합 {weld_mm}mm: {before:,} -> {len(tris):,} 삼각형')
    tris = tris.astype(np.float32)

    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norm = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, norm, out=np.zeros_like(n), where=norm > 0).astype(np.float32)

    with open(stl_path, 'wb') as f:
        f.write(b'converted from COLLADA by dae_to_stl.py'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for normal, tri in zip(n, tris):
            f.write(normal.tobytes() + tri.tobytes() + b'\x00\x00')

    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    print(f'{len(tris)} 삼각형, 크기 {np.round((hi - lo) * 1000, 1)} mm -> {stl_path}')


if __name__ == '__main__':
    convert(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else None)
