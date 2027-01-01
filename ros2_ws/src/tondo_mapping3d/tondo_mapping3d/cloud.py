"""Logica pura (NumPy) per decodifica, trasformazione e downsampling di nuvole.

Questo modulo non importa ROS: e' importabile e testabile senza runtime.
Le nuvole sono rappresentate da :class:`CloudData` con coordinate ``xyz``
``float32 (N, 3)`` e colori ``rgb`` ``uint8 (N, 3)``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Mapping, Sequence, Union

import numpy as np

__all__ = [
    'CloudData',
    'decode_pointcloud2',
    'transform_cloud',
    'voxel_downsample',
    'subsample_cloud',
    'make_pointcloud2_fields',
    'encode_pointcloud2',
]

# Mappa dei datatype PointCloud2 (sensor_msgs/PointField) verso NumPy.
_POINT_FIELD_TYPES = {
    1: np.dtype(np.int8),
    2: np.dtype(np.uint8),
    3: np.dtype(np.int16),
    4: np.dtype(np.uint16),
    5: np.dtype(np.int32),
    6: np.dtype(np.uint32),
    7: np.dtype(np.float32),
    8: np.dtype(np.float64),
}

# Costanti datatype PointCloud2 (valori di sensor_msgs/PointField).
POINT_FIELD_UINT32 = 6
POINT_FIELD_FLOAT32 = 7


@dataclass
class CloudData:
    """Nuvola di punti densa: ``xyz`` float32 (N,3) e ``rgb`` uint8 (N,3)."""

    xyz: np.ndarray
    rgb: np.ndarray

    def __post_init__(self) -> None:
        self.xyz = np.ascontiguousarray(self.xyz, dtype=np.float32)
        self.rgb = np.ascontiguousarray(self.rgb, dtype=np.uint8)
        if self.xyz.ndim != 2 or self.xyz.shape[1] != 3:
            raise ValueError('xyz deve avere forma (N, 3)')
        if self.rgb.ndim != 2 or self.rgb.shape[1] != 3:
            raise ValueError('rgb deve avere forma (N, 3)')
        if self.xyz.shape[0] != self.rgb.shape[0]:
            raise ValueError('xyz e rgb devono avere lo stesso numero di punti')

    def __len__(self) -> int:
        return int(self.xyz.shape[0])


def _normalize_fields(fields: Sequence[Union[Mapping, object]]) -> List[Dict[str, int]]:
    """Accetta campi come dict o oggetti con name/datatype/count/offset."""
    normalized: List[Dict[str, int]] = []
    for field in fields:
        if isinstance(field, Mapping):
            name = field['name']
            datatype = int(field['datatype'])
            count = int(field['count'])
            offset = int(field['offset'])
        else:
            name = field.name
            datatype = int(field.datatype)
            count = int(field.count)
            offset = int(field.offset)
        if datatype not in _POINT_FIELD_TYPES:
            raise ValueError(f'datatype PointCloud2 non supportato: {datatype}')
        if count < 1:
            raise ValueError(f'count deve essere >= 1 per il campo {name!r}')
        if offset < 0:
            raise ValueError(f'offset negativo per il campo {name!r}')
        normalized.append({'name': str(name), 'datatype': datatype,
                           'count': count, 'offset': offset})
    return normalized


def _build_structured_dtype(fields: List[Dict[str, int]], point_step: int,
                            is_bigendian: bool) -> np.dtype:
    """Costruisce un dtype strutturato che rispetta offset e point_step."""
    endian = '>' if is_bigendian else '<'
    entries = []
    last_end = 0
    for field in fields:
        base = _POINT_FIELD_TYPES[field['datatype']].newbyteorder(endian)
        itemsize = base.itemsize
        if field['count'] > 1:
            base = np.dtype((base, field['count']))
        entries.append((field['name'], base, field['offset']))
        field_end = field['offset'] + field['count'] * itemsize
        if field_end > last_end:
            last_end = field_end
    if last_end > point_step:
        raise ValueError(
            f'campo oltre point_step: fine {last_end} > point_step {point_step}')
    if last_end < point_step:
        entries.append(('_pad', np.dtype((np.uint8, point_step - last_end)), last_end))
    dtype = np.dtype({'names': [e[0] for e in entries],
                      'formats': [e[1] for e in entries],
                      'offsets': [e[2] for e in entries],
                      'itemsize': point_step})
    if dtype.itemsize != point_step:
        raise ValueError(
            f'dtype strutturato ({dtype.itemsize}) != point_step ({point_step})')
    return dtype


def _extract_rgb(raw: np.ndarray) -> np.ndarray:
    """Estrae RGB uint8 da un campo 32 bit (float32 o uint32, packed RGB)."""
    packed = raw.view(np.uint32)
    rgb = np.empty((packed.shape[0], 3), dtype=np.uint8)
    rgb[:, 0] = (packed >> 16) & 0xFF
    rgb[:, 1] = (packed >> 8) & 0xFF
    rgb[:, 2] = packed & 0xFF
    return rgb


def decode_pointcloud2(data: bytes,
                       fields: Sequence[Union[Mapping, object]],
                       point_step: int,
                       row_step: int,
                       height: int,
                       width: int,
                       is_bigendian: bool = False,
                       stride: int = 1) -> CloudData:
    """Decodifica il payload binario PointCloud2 in :class:`CloudData`.

    ``fields`` puo' essere una lista di dict o di oggetti con i campi
    ``name``, ``datatype``, ``count``, ``offset``. Sono supportati i campi
    Kinect ``x``, ``y``, ``z`` (FLOAT32) e ``rgb`` come FLOAT32 (RGB packed
    nei 24 bit bassi) oppure UINT32. I punti con NaN/inf in x, y o z sono
    scartati. ``stride`` subsample i punti in ingresso (1 = tutti).
    """
    if stride < 1:
        raise ValueError('stride deve essere >= 1')
    if height < 1 or width < 1:
        raise ValueError('height e width devono essere >= 1')
    if point_step < 4:
        raise ValueError('point_step troppo piccolo')
    if row_step < width * point_step:
        raise ValueError('row_step incoerente con width e point_step')

    fields = _normalize_fields(fields)
    names = {f['name'] for f in fields}
    missing = {'x', 'y', 'z'} - names
    if missing:
        raise ValueError(f'campi mancanti: {sorted(missing)}')

    n_points = height * width
    needed = n_points * point_step
    if len(data) < needed:
        raise ValueError(
            f'data troppo corta: {len(data)} byte < {needed} necessari')

    dtype = _build_structured_dtype(fields, point_step, is_bigendian)
    buffer = np.frombuffer(data[:needed], dtype=dtype)
    if stride > 1:
        buffer = buffer[::stride]

    xyz = np.column_stack([
        buffer['x'].astype(np.float32, copy=False),
        buffer['y'].astype(np.float32, copy=False),
        buffer['z'].astype(np.float32, copy=False),
    ]).astype(np.float32, copy=False)

    if 'rgb' in names:
        rgb = _extract_rgb(buffer['rgb'])
    else:
        rgb = np.zeros((xyz.shape[0], 3), dtype=np.uint8)

    finite = np.isfinite(xyz).all(axis=1)
    if not finite.all():
        xyz = xyz[finite]
        rgb = rgb[finite]

    return CloudData(xyz=xyz, rgb=rgb)


def transform_cloud(cloud: CloudData, matrix: np.ndarray) -> CloudData:
    """Applica una trasformazione omogenea 4x4, preservando i colori."""
    m = np.asarray(matrix, dtype=np.float64)
    if m.shape != (4, 4):
        raise ValueError('matrix deve essere una 4x4 omogenea')
    xyz = cloud.xyz.astype(np.float64)
    ones = np.ones((xyz.shape[0], 1), dtype=np.float64)
    transformed = np.hstack([xyz, ones]) @ m.T
    return CloudData(xyz=transformed[:, :3].astype(np.float32),
                     rgb=cloud.rgb.copy())


def subsample_cloud(cloud: CloudData, stride: int) -> CloudData:
    """Subsample deterministico ogni ``stride``-esimo punto."""
    if stride < 1:
        raise ValueError('stride deve essere >= 1')
    return CloudData(xyz=cloud.xyz[::stride], rgb=cloud.rgb[::stride])


def voxel_downsample(cloud: CloudData, voxel_size: float = 0.05,
                     max_points: int = 300000) -> CloudData:
    """Downsampling a griglia di voxel vettorizzato e deterministico.

    Per ogni voxel occupato restituisce la media di ``xyz`` e ``rgb``.
    L'ordinamento e' deterministico (voxel index crescente). Se il numero
    di voxel supera ``max_points`` viene applicato uno stride uniforme.
    """
    if voxel_size <= 0.0:
        raise ValueError('voxel_size deve essere > 0')
    if max_points < 1:
        raise ValueError('max_points deve essere >= 1')
    n = cloud.xyz.shape[0]
    if n == 0:
        return CloudData(xyz=np.empty((0, 3), dtype=np.float32),
                         rgb=np.empty((0, 3), dtype=np.uint8))

    xyz = cloud.xyz
    indices = np.floor(xyz / voxel_size).astype(np.int64)
    # Codifica i voxel in un unico int64 con offset per evitare collisioni.
    offset = 1 << 20
    encoded = (
        (indices[:, 0] + offset).astype(np.int64) << 40
        | (indices[:, 1] + offset).astype(np.int64) << 20
        | (indices[:, 2] + offset).astype(np.int64)
    )
    order = np.argsort(encoded, kind='stable')
    sorted_encoded = encoded[order]
    change = np.concatenate(([True], sorted_encoded[1:] != sorted_encoded[:-1]))
    first_index = np.nonzero(change)[0]
    boundaries = np.append(first_index, order.shape[0])

    start = boundaries[:-1]
    end = boundaries[1:]
    counts = (end - start).astype(np.float64)

    mean_xyz = np.empty((start.shape[0], 3), dtype=np.float64)
    for axis in range(3):
        values = xyz[order, axis].astype(np.float64)
        mean_xyz[:, axis] = np.add.reduceat(values, start) / counts
    mean_rgb = np.empty((start.shape[0], 3), dtype=np.float64)
    for axis in range(3):
        values = cloud.rgb[order, axis].astype(np.float64)
        mean_rgb[:, axis] = np.add.reduceat(values, start) / counts

    result_xyz = mean_xyz.astype(np.float32)
    result_rgb = np.clip(mean_rgb, 0, 255).round().astype(np.uint8)

    if result_xyz.shape[0] > max_points:
        stride = -(-result_xyz.shape[0] // max_points)  # ceil division
        result_xyz = result_xyz[::stride]
        result_rgb = result_rgb[::stride]

    return CloudData(xyz=result_xyz, rgb=result_rgb)


def make_pointcloud2_fields() -> List[Dict[str, int]]:
    """Campi PointCloud2 canonici prodotti da :func:`encode_pointcloud2`."""
    return [
        {'name': 'x', 'offset': 0, 'datatype': POINT_FIELD_FLOAT32, 'count': 1},
        {'name': 'y', 'offset': 4, 'datatype': POINT_FIELD_FLOAT32, 'count': 1},
        {'name': 'z', 'offset': 8, 'datatype': POINT_FIELD_FLOAT32, 'count': 1},
        {'name': 'rgb', 'offset': 12, 'datatype': POINT_FIELD_UINT32, 'count': 1},
    ]


def encode_pointcloud2(cloud: CloudData, frame_id: str = 'map',
                       stamp_sec: int = 0, stamp_nanosec: int = 0) -> Dict:
    """Codifica :class:`CloudData` in un payload PointCloud2 binario.

    Restituisce un dict con ``data`` (byte), ``fields``, ``point_step``,
    ``row_step``, ``height``, ``width``, ``is_dense``, ``is_bigendian``,
    ``frame_id``, ``stamp_sec`` e ``stamp_nanosec``. Il campo ``rgb`` e'
    packed come uint32 ``(r << 16) | (g << 8) | b``.
    """
    n = cloud.xyz.shape[0]
    point_step = 16
    rgb_packed = (
        (cloud.rgb[:, 0].astype(np.uint32) << 16)
        | (cloud.rgb[:, 1].astype(np.uint32) << 8)
        | cloud.rgb[:, 2].astype(np.uint32)
    )
    buffer = np.empty((n, point_step), dtype=np.uint8)
    xyz_view = buffer[:, :12].view(np.float32).reshape(n, 3)
    xyz_view[:] = cloud.xyz
    buffer[:, 12:16] = rgb_packed.view(np.uint8).reshape(n, 4)
    return {
        'data': buffer.tobytes(),
        'fields': make_pointcloud2_fields(),
        'point_step': point_step,
        'row_step': point_step * n,
        'height': 1,
        'width': n,
        'is_dense': True,
        'is_bigendian': False,
        'frame_id': frame_id,
        'stamp_sec': int(stamp_sec),
        'stamp_nanosec': int(stamp_nanosec),
    }
