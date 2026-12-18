from pathlib import Path

import pytest

from sim.ingest.convert_cad import asset_name, parse_args


@pytest.mark.parametrize(
    "file_name, expected",
    [
        ("TRANSFORMADOR (STEP).stp", "transformador_step"),
        ("Dry-type transformer.STEP", "dry_type_transformer"),
        ("bobina_montada.iam", "bobina_montada"),
    ],
)
def test_asset_name(file_name, expected):
    assert asset_name(Path(file_name)) == expected


def test_asset_name_rejects_non_ascii_only():
    with pytest.raises(ValueError, match="--name"):
        asset_name(Path("高压线圈.step"))


def test_parse_args_defaults():
    args = parse_args(["a.stp"])
    assert args.tess_lod == 2 and not args.no_instancing and args.name is None


@pytest.mark.parametrize("argv", [["a.stp", "--name", "Bad Name"], ["a.stp", "--tess-lod", "7"]])
def test_parse_args_rejects_bad_values(argv):
    with pytest.raises(SystemExit):
        parse_args(argv)
