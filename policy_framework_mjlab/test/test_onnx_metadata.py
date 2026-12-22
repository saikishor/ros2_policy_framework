# Copyright 2026 PAL Robotics S.L.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Metadata shown and set by scripts/onnx_metadata.py."""

import importlib.util
import os
import shutil

import pytest

# Not a rosdep key, so not a dependency of the package.
onnx = pytest.importorskip("onnx")
external_data_helper = pytest.importorskip("onnx.external_data_helper")
numpy_helper = pytest.importorskip("onnx.numpy_helper")

HERE = os.path.dirname(__file__)
MODEL = os.path.join(
    HERE, "..", "..", "policy_framework", "test", "fixtures", "models", "affine.onnx"
)
SCRIPT = os.path.join(HERE, "..", "scripts", "onnx_metadata.py")
spec = importlib.util.spec_from_file_location("onnx_metadata", SCRIPT)
script = importlib.util.module_from_spec(spec)
spec.loader.exec_module(script)


@pytest.fixture
def model(tmp_path):
    return shutil.copy(MODEL, str(tmp_path / "model.onnx"))


def metadata(path):
    return {p.key: p.value for p in onnx.load(str(path)).metadata_props}


def test_show_lists_every_field(model, capsys):
    script.main(["show", model])
    out = capsys.readouterr().out
    assert "2 metadata fields" in out
    assert "joint_names (2 values): a,b\n" in out
    assert "action_scale (2 values): 0.5,0.5\n" in out


def test_show_one_field_prints_its_raw_value(model, capsys):
    script.main(["show", model, "joint_names"])
    assert capsys.readouterr().out == "a,b\n"


def test_show_a_missing_field_fails(model):
    with pytest.raises(SystemExit, match="No metadata field nope"):
        script.main(["show", model, "nope"])


def test_set_replaces_and_adds_only_the_given_fields(model):
    before = onnx.load(model)
    os.chmod(model, 0o640)
    script.main(["set", model, "action_scale=-0.1,0.2", "note=a=b"])
    assert metadata(model) == {"joint_names": "a,b", "action_scale": "-0.1,0.2", "note": "a=b"}
    after = onnx.load(model)
    onnx.checker.check_model(after)
    assert after.graph == before.graph
    assert os.stat(model).st_mode & 0o777 == 0o640
    assert os.listdir(os.path.dirname(model)) == ["model.onnx"]


def test_set_warns_when_the_number_of_values_changes(model, capsys):
    script.main(["set", model, "action_scale=0.1"])
    assert "action_scale had 2 values, now 1" in capsys.readouterr().err


def test_output_leaves_the_model_unchanged(model, tmp_path):
    script.main(["set", model, "note=x", "-o", str(tmp_path / "new.onnx")])
    assert "note" not in metadata(model)
    assert metadata(tmp_path / "new.onnx")["note"] == "x"


def test_set_writes_through_a_symlink(model, tmp_path):
    link = tmp_path / "link.onnx"
    link.symlink_to(model)
    script.main(["set", str(link), "note=x"])
    assert link.is_symlink()
    assert metadata(model)["note"] == "x"


def test_a_directory_is_its_first_model_by_name(model, tmp_path):
    shutil.copy(MODEL, str(tmp_path / "a.onnx"))
    script.main(["set", str(tmp_path), "note=x"])
    assert "note" in metadata(tmp_path / "a.onnx")
    assert "note" not in metadata(model)


def test_external_weights_stay_next_to_the_model(model, tmp_path):
    # Not save_as_external_data: the onnx of Ubuntu 22.04 (1.7) does not have it.
    external = onnx.load(model)
    for tensor in external.graph.initializer:
        array = numpy_helper.to_array(tensor)
        tensor.CopyFrom(numpy_helper.from_array(array, tensor.name))  # as raw data
        external_data_helper.set_external_data(tensor, location="weights.bin")
    onnx.save(external, model)
    weights = (tmp_path / "weights.bin").read_bytes()
    assert weights
    script.main(["set", model, "note=x"])
    assert (tmp_path / "weights.bin").read_bytes() == weights
    onnx.checker.check_model(model)
    (tmp_path / "other").mkdir()
    with pytest.raises(SystemExit, match="external weights"):
        script.main(["set", model, "note=y", "-o", str(tmp_path / "other" / "m.onnx")])


@pytest.mark.parametrize("content", [b"", b"not a model"])
def test_a_file_that_is_not_a_model_is_refused_and_kept(tmp_path, content):
    path = tmp_path / "bad.onnx"
    path.write_bytes(content)
    with pytest.raises(SystemExit, match="Not an ONNX model"):
        script.main(["set", str(path), "note=x"])
    assert path.read_bytes() == content


def test_set_needs_key_value(model):
    with pytest.raises(SystemExit):
        script.main(["set", model, "note"])
