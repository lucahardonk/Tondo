"""Test per il modulo storage di tondo_mapping3d (PCD binario + metadati YAML)."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tondo_mapping3d.cloud import CloudData
from tondo_mapping3d.storage import load_map, save_map, validate_file_name


def make_cloud() -> CloudData:
    """Nuvola di prova con valori esatti in float32/uint8."""
    xyz = np.array(
        [
            [1.0, -2.5, 0.25],
            [0.5, 3.0, -1.75],
            [-4.0, 0.0, 2.125],
        ],
        dtype=np.float32,
    )
    rgb = np.array(
        [
            [255, 128, 0],
            [10, 200, 255],
            [1, 2, 3],
        ],
        dtype=np.uint8,
    )
    return CloudData(xyz=xyz, rgb=rgb)


# ---------------------------------------------------------------------------
# validate_file_name
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("name", ["site", "my-map_1.2", "A", "map-2.0_final"])
def test_validate_file_name_valid(name):
    assert validate_file_name(name) == name


@pytest.mark.parametrize(
    "name",
    [
        "../evil",
        "a/b",
        "",
        ".",
        "..",
        "my map",
        "a" * 65,
    ],
)
def test_validate_file_name_invalid(name):
    with pytest.raises(ValueError):
        validate_file_name(name)


@pytest.mark.parametrize("value", [123, None, 4.5, ["site"]])
def test_validate_file_name_non_string(value):
    with pytest.raises(ValueError):
        validate_file_name(value)


def test_validate_file_name_max_length_ok():
    name = "a" * 64
    assert validate_file_name(name) == name


# ---------------------------------------------------------------------------
# save_map / load_map round-trip
# ---------------------------------------------------------------------------


def test_save_load_roundtrip(tmp_path):
    cloud = make_cloud()
    directory = str(tmp_path / "maps")
    paths = save_map(
        directory,
        "site",
        cloud,
        frame_id="odom",
        voxel_size=0.1,
    )

    loaded, metadata = load_map(directory, "site")

    assert np.array_equal(loaded.xyz, cloud.xyz)
    assert np.array_equal(loaded.rgb, cloud.rgb)
    assert loaded.xyz.dtype == np.float32
    assert loaded.rgb.dtype == np.uint8

    assert metadata["frame_id"] == "odom"
    assert metadata["voxel_size"] == pytest.approx(0.1)
    assert metadata["points"] == 3

    assert Path(paths["pcd"]).is_file()
    assert Path(paths["yaml"]).is_file()
    assert paths["pcd"].endswith("site.pcd")
    assert paths["yaml"].endswith("site.yaml")


def test_save_map_creates_directory(tmp_path):
    cloud = make_cloud()
    directory = str(tmp_path / "a" / "b" / "maps")
    assert not Path(directory).exists()

    paths = save_map(directory, "site", cloud)

    assert Path(directory).is_dir()
    assert Path(paths["pcd"]).is_file()
    assert Path(paths["yaml"]).is_file()


def test_load_map_missing_file_raises(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_map(str(tmp_path), "nonexistent")


def test_save_map_invalid_name_raises(tmp_path):
    cloud = make_cloud()
    with pytest.raises(ValueError):
        save_map(str(tmp_path), "../evil", cloud)
    with pytest.raises(ValueError):
        save_map(str(tmp_path), "a/b", cloud)


# ---------------------------------------------------------------------------
# PCD header
# ---------------------------------------------------------------------------


def test_pcd_header_content(tmp_path):
    cloud = make_cloud()
    n = len(cloud)
    paths = save_map(str(tmp_path), "site", cloud)

    with open(paths["pcd"], "rb") as handle:
        content = handle.read()
    header_block = content[: content.find(b"\n", content.find(b"DATA binary")) + 1]
    header_text = header_block.decode("ascii")

    assert "DATA binary" in header_text
    assert "FIELDS x y z rgb" in header_text
    assert f"POINTS {n}" in header_text
