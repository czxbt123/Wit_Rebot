import json
from importlib.resources import files

from wit_core.safety import classify_object_write


def test_canonical_dictionary_is_packaged_once():
    path = files("wit_core.resources").joinpath("wit_object_dictionary.json")
    entries = json.loads(path.read_text(encoding="utf-8"))
    assert len(entries) == 373
    assert len({entry["key"] for entry in entries}) == len(entries)


def test_runtime_objects_require_dedicated_api():
    policy = classify_object_write("6040:00", "RW")
    assert policy.name == "runtime_owned"
    assert policy.generic_write_allowed is False
    assert policy.requires_disabled is True


def test_normal_tuning_write_requires_disabled_motor():
    policy = classify_object_write("2002:02", "RW")
    assert policy.name == "disabled_only"
    assert policy.generic_write_allowed is True
    assert policy.requires_disabled is True


def test_store_command_is_not_a_generic_write():
    policy = classify_object_write("1010:01", "RW")
    assert policy.name == "dedicated_command"
    assert policy.generic_write_allowed is False
    assert policy.requires_exclusive_maintenance is True
