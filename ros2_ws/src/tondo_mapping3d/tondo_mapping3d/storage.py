"""Salvataggio e caricamento mappe: PCD binario v0.7 + metadati YAML.

I file sono scritti in modo atomico (file temporaneo + ``os.replace``).
Sono ammessi solo nomi semplici (nessun separatore di percorso) per
evitare path traversal: il percorso risolto deve restare dentro la
directory di destinazione.
"""

from __future__ import annotations

import os
import re
import tempfile
from typing import Dict, Tuple

import numpy as np
import yaml

from .cloud import CloudData

__all__ = ['save_map', 'load_map', 'validate_file_name']

# Nome semplice: inizia con alfanumerico, poi alfanumerico, punto, underscore,
# trattino; lunghezza totale 1..64.
_FILE_NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,63}$')


def validate_file_name(file_name: str) -> str:
    """Valida un nome file semplice e lo restituisce invariato."""
    if not isinstance(file_name, str) or not _FILE_NAME_RE.match(file_name):
        raise ValueError(f'nome file non valido: {file_name!r}')
    if file_name in ('.', '..'):
        raise ValueError(f'nome file non valido: {file_name!r}')
    return file_name


def _safe_path(directory: str, file_name: str) -> str:
    directory = os.path.abspath(directory)
    path = os.path.abspath(os.path.join(directory, file_name))
    if os.path.commonpath([directory, path]) != directory:
        raise ValueError('il percorso risolto esce dalla directory di destinazione')
    return path


def _atomic_write(path: str, data) -> None:
    directory = os.path.dirname(path)
    fd, tmp_path = tempfile.mkstemp(dir=directory, prefix='.tmp_map3d_')
    try:
        with os.fdopen(fd, 'wb') as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_path, path)
    except BaseException:
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)
        raise


def _pack_rgb(rgb: np.ndarray) -> np.ndarray:
    return (
        (rgb[:, 0].astype(np.uint32) << 16)
        | (rgb[:, 1].astype(np.uint32) << 8)
        | rgb[:, 2].astype(np.uint32)
    )


def _build_pcd(cloud: CloudData) -> bytes:
    n = cloud.xyz.shape[0]
    header_lines = [
        '# .PCD v0.7 - Point Cloud Data file format',
        'VERSION 0.7',
        'FIELDS x y z rgb',
        'SIZE 4 4 4 4',
        'TYPE F F F U',
        'COUNT 1 1 1 1',
        f'WIDTH {n}',
        'HEIGHT 1',
        'VIEWPOINT 0 0 0 1 0 0 0',
        f'POINTS {n}',
        'DATA binary',
    ]
    header = ('\n'.join(header_lines) + '\n').encode('ascii')
    dtype = np.dtype({'names': ['x', 'y', 'z', 'rgb'],
                      'formats': ['<f4', '<f4', '<f4', '<u4'],
                      'offsets': [0, 4, 8, 12],
                      'itemsize': 16})
    points = np.empty(n, dtype=dtype)
    points['x'] = cloud.xyz[:, 0]
    points['y'] = cloud.xyz[:, 1]
    points['z'] = cloud.xyz[:, 2]
    points['rgb'] = _pack_rgb(cloud.rgb)
    return header + points.tobytes()


def save_map(directory: str,
             file_name: str,
             cloud: CloudData,
             frame_id: str = 'map',
             voxel_size: float = 0.05) -> Dict[str, str]:
    """Salva nuvola e metadati; restituisce i percorsi dei file scritti."""
    validate_file_name(file_name)
    os.makedirs(directory, exist_ok=True)
    pcd_path = _safe_path(directory, file_name + '.pcd')
    yaml_path = _safe_path(directory, file_name + '.yaml')

    _atomic_write(pcd_path, _build_pcd(cloud))
    metadata = {
        'file_name': file_name,
        'frame_id': frame_id,
        'voxel_size': float(voxel_size),
        'points': int(cloud.xyz.shape[0]),
        'xyz_dtype': 'float32',
        'rgb_dtype': 'uint8',
        'pcd_format': 'binary v0.7',
    }
    _atomic_write(yaml_path,
                  yaml.safe_dump(metadata, sort_keys=True).encode('utf-8'))
    return {'pcd': pcd_path, 'yaml': yaml_path}


def _parse_pcd_header(lines) -> Tuple[Dict[str, str], int]:
    header: Dict[str, str] = {}
    data_line_index = None
    for i, raw in enumerate(lines):
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        key, _, value = line.partition(' ')
        header[key.upper()] = value.strip()
        if key.upper() == 'DATA':
            data_line_index = i
    if data_line_index is None:
        raise ValueError('PCD non valido: manca la riga DATA')
    if header.get('DATA') != 'binary':
        raise ValueError('PCD non valido: solo DATA binary e supportata')
    if header.get('FIELDS') != 'x y z rgb':
        raise ValueError('PCD non valido: campi attesi "x y z rgb"')
    if header.get('SIZE') != '4 4 4 4':
        raise ValueError('PCD non valido: SIZE atteso "4 4 4 4"')
    if header.get('TYPE') != 'F F F U':
        raise ValueError('PCD non valido: TYPE atteso "F F F U"')
    if header.get('COUNT') != '1 1 1 1':
        raise ValueError('PCD non valido: COUNT atteso "1 1 1 1"')
    if header.get('HEIGHT') != '1':
        raise ValueError('PCD non valido: HEIGHT atteso 1')
    return header, data_line_index


def load_map(directory: str, file_name: str) -> Tuple[CloudData, Dict]:
    """Carica nuvola e metadati; le coordinate e i colori sono preservati."""
    validate_file_name(file_name)
    pcd_path = _safe_path(directory, file_name + '.pcd')
    yaml_path = _safe_path(directory, file_name + '.yaml')
    if not os.path.isfile(pcd_path):
        raise FileNotFoundError(f'file PCD non trovato: {pcd_path}')
    if not os.path.isfile(yaml_path):
        raise FileNotFoundError(f'metadati YAML non trovati: {yaml_path}')

    with open(pcd_path, 'rb') as handle:
        content = handle.read()

    # Il header termina al primo '\n' dopo la riga DATA.
    end = content.find(b'\n', content.find(b'DATA binary'))
    if end < 0:
        raise ValueError('PCD non valido: header incompleto')
    header_block = content[:end + 1].decode('ascii')
    header, _ = _parse_pcd_header(header_block.split('\n'))
    n = int(header['WIDTH'])
    if int(header.get('POINTS', n)) != n:
        raise ValueError('PCD non valido: POINTS != WIDTH')

    payload = content[end + 1:]
    if len(payload) < n * 16:
        raise ValueError('PCD non valido: payload binario troppo corto')
    dtype = np.dtype({'names': ['x', 'y', 'z', 'rgb'],
                      'formats': ['<f4', '<f4', '<f4', '<u4'],
                      'offsets': [0, 4, 8, 12],
                      'itemsize': 16})
    points = np.frombuffer(payload[:n * 16], dtype=dtype)
    xyz = np.column_stack([points['x'], points['y'], points['z']]).astype(np.float32)
    rgb_packed = points['rgb']
    rgb = np.empty((n, 3), dtype=np.uint8)
    rgb[:, 0] = (rgb_packed >> 16) & 0xFF
    rgb[:, 1] = (rgb_packed >> 8) & 0xFF
    rgb[:, 2] = rgb_packed & 0xFF

    with open(yaml_path, 'r', encoding='utf-8') as handle:
        metadata = yaml.safe_load(handle)
    if not isinstance(metadata, dict):
        raise ValueError('metadati YAML non validi')

    return CloudData(xyz=xyz, rgb=rgb), metadata
