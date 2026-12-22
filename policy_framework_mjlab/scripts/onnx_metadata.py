#!/usr/bin/env python3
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
"""Show or set the metadata of an ONNX model (the joints, gains, scales... the stages read).

  ros2 run policy_framework_mjlab onnx_metadata.py show policy.onnx              # every field
  ros2 run policy_framework_mjlab onnx_metadata.py show policy.onnx joint_names  # its raw value only
  ros2 run policy_framework_mjlab onnx_metadata.py set policy.onnx goal_root_body=pelvis_link

MODEL is an .onnx file or, like the model_path parameter, a directory (its first .onnx file by
name). `set` adds a field or replaces its value, in the file itself unless --output is given.
"""

import argparse
import os
import shutil
import sys
import tempfile
from pathlib import Path

try:
    from google.protobuf.message import DecodeError
    import onnx
    from onnx.external_data_helper import uses_external_data
except ImportError as e:
    sys.exit(f"{e}: install it with 'sudo apt install python3-onnx' or 'pip install onnx'")


def resolve(path):
    """Return the model file of a path, with the rule of OnnxInference::resolve_model_path()."""
    path = Path(path)
    if not path.is_dir():
        return path
    files = sorted(f for f in path.iterdir() if f.suffix == ".onnx" and f.is_file())
    if not files:
        raise ValueError(f"No .onnx file in directory: {path}")
    return files[0]


def load(path):
    """Load a model without its external weights: they are not needed and stay untouched."""
    try:
        model = onnx.load(str(path), load_external_data=False)
    except DecodeError as e:
        raise ValueError(f"Not an ONNX model: {path}") from e
    if not model.HasField("graph"):
        raise ValueError(f"Not an ONNX model: {path}")
    return model


def save(model, path, source):
    """Write a model through a temporary file: a failure never leaves a truncated model."""
    mode_of = path if path.exists() else source
    path = path.resolve()  # write through a symlink instead of replacing it
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), suffix=".tmp")
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(model.SerializeToString())
        shutil.copymode(mode_of, tmp)  # mkstemp() creates private files
        os.replace(tmp, path)
    except BaseException:
        os.unlink(tmp)
        raise


def metadata_of(model):
    """Return the metadata fields of a model as a dict."""
    return {p.key: p.value for p in model.metadata_props}


def count(value):
    """Return the number of values of a comma separated field."""
    return len(value.split(",")) if value else 0


def show(args):
    path = resolve(args.model)
    metadata = metadata_of(load(path))
    missing = [k for k in args.keys if k not in metadata]
    if missing:
        raise ValueError(
            f"No metadata field {', '.join(missing)} in {path} (it has: {', '.join(metadata)})"
        )
    if len(args.keys) == 1:
        print(metadata[args.keys[0]])  # as is, for scripts
        return
    print(f"{path}: {len(metadata)} metadata fields")
    for key in args.keys or metadata:
        print(f"{key} ({count(metadata[key])} values): {metadata[key]}")


def field(arg):
    """Parse a KEY=VALUE argument."""
    key, sep, value = arg.partition("=")
    if not key or not sep:
        raise argparse.ArgumentTypeError(f"'{arg}' is not KEY=VALUE")
    return key, value


def set_fields(args):
    path = resolve(args.model)
    output = Path(args.output) if args.output else path
    model = load(path)
    same_directory = output.resolve().parent == path.resolve().parent
    if not same_directory and any(uses_external_data(t) for t in model.graph.initializer):
        raise ValueError(f"{path} has external weights: --output must be in the same directory")
    metadata = metadata_of(model)
    for key, value in args.fields:
        old = metadata.get(key)
        metadata[key] = value
        if old is None:
            print(f"{key}: added {value}")
            continue
        print(f"{key}: {old} -> {value}")
        if count(old) != count(value):
            print(f"Warning: {key} had {count(old)} values, now {count(value)}", file=sys.stderr)
    onnx.helper.set_model_props(model, metadata)
    save(model, output, path)
    print(f"Saved {output}")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", metavar="{show,set}", required=True)
    p = commands.add_parser("show", help="show the metadata fields")
    p.add_argument("model", metavar="MODEL", help=".onnx file or directory holding it")
    p.add_argument("keys", metavar="KEY", nargs="*", help="only these; one: its raw value")
    p.set_defaults(run=show)
    p = commands.add_parser("set", help="add metadata fields or replace their value")
    p.add_argument("model", metavar="MODEL", help=".onnx file or directory holding it")
    p.add_argument("fields", metavar="KEY=VALUE", nargs="+", type=field)
    p.add_argument("-o", "--output", metavar="FILE", help="write here, leave MODEL unchanged")
    p.set_defaults(run=set_fields)
    args = parser.parse_args(argv)
    try:
        args.run(args)
    except (OSError, ValueError) as e:
        sys.exit(f"Error: {e}")


if __name__ == "__main__":
    main()
