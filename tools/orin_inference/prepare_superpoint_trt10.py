#!/usr/bin/env python3
"""Create an Orin/TensorRT 10 SuperPoint ONNX copy with INT32 shape values."""

import argparse
import hashlib
import os
from pathlib import Path
import sys

try:
    import onnx
    from onnx import TensorProto, helper
except ImportError as exc:
    raise SystemExit("onnx Python package is required (python3 -m pip install onnx)") from exc


EXPECTED_GATHERS = {
    "Gather_32": ("57", {"Unsqueeze_40", "Unsqueeze_50"}),
    "Gather_35": ("60", {"Unsqueeze_41", "Mul_47"}),
    "Gather_38": ("63", {"Unsqueeze_42", "Mul_49"}),
}


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def value_types(model):
    types = {}
    for value in (*model.graph.input, *model.graph.value_info, *model.graph.output):
        if value.type.HasField("tensor_type"):
            types[value.name] = value.type.tensor_type.elem_type
    for tensor in model.graph.initializer:
        types[tensor.name] = tensor.data_type
    return types


def validate_and_patch(model, inferred_source):
    if not any(opset.domain in ("", "ai.onnx") and opset.version >= 6
               for opset in model.opset_import):
        raise ValueError("model must use the standard ONNX domain at opset 6 or newer")

    node_names = [node.name for node in model.graph.node]
    if len(node_names) != len(set(node_names)):
        raise ValueError("model contains duplicate node names; refusing ambiguous patch")
    nodes_by_name = {node.name: node for node in model.graph.node}
    types = value_types(inferred_source)

    for node_name, (output_name, expected_consumers) in EXPECTED_GATHERS.items():
        node = nodes_by_name.get(node_name)
        if node is None or node.op_type != "Gather" or list(node.output) != [output_name]:
            raise ValueError(
                f"expected {node_name} to be a Gather with sole output {output_name!r}"
            )
        if types.get(output_name) != TensorProto.INT64:
            raise ValueError(f"{node_name} output {output_name} must be INT64")

        consumers = {candidate.name for candidate in model.graph.node
                     if output_name in candidate.input}
        if consumers != expected_consumers:
            raise ValueError(
                f"unexpected consumers for {output_name}: expected "
                f"{sorted(expected_consumers)}, found {sorted(consumers)}"
            )

    existing_values = set(types)
    existing_values.update(value for node in model.graph.node
                            for value in (*node.input, *node.output))
    cast_specs = []
    for node_name, (output_name, _) in EXPECTED_GATHERS.items():
        cast_value = f"{output_name}_trt10_int32"
        cast_node = f"Cast_{output_name}_trt10_int32"
        if cast_value in existing_values or cast_node in nodes_by_name:
            raise ValueError(f"patch target already exists: {cast_node}/{cast_value}")
        cast_specs.append((node_name, output_name, cast_value, cast_node))

    # Rewire the shape-only consumers, keeping each Gather output available to its Cast.
    for _, output_name, cast_value, _ in cast_specs:
        for node in model.graph.node:
            node.input[:] = [cast_value if value == output_name else value
                             for value in node.input]

    insertions = []
    for node_name, output_name, cast_value, cast_node_name in cast_specs:
        cast_node = helper.make_node(
            "Cast",
            [output_name],
            [cast_value],
            name=cast_node_name,
            to=TensorProto.INT32,
        )
        node_index = next(i for i, node in enumerate(model.graph.node)
                          if node.name == node_name)
        insertions.append((node_index + 1, cast_node))
    for index, cast_node in sorted(insertions, reverse=True):
        model.graph.node.insert(index, cast_node)

    return [(node_name, output_name, cast_value)
            for node_name, output_name, cast_value, _ in cast_specs]


def verify_patched_model(model, patches):
    affected_values = {cast_value for _, _, cast_value in patches}
    while True:
        downstream_values = {
            output
            for node in model.graph.node
            if any(value in affected_values for value in node.input)
            for output in node.output
        }
        new_values = downstream_values - affected_values
        if not new_values:
            break
        affected_values.update(new_values)

    for index in reversed(range(len(model.graph.value_info))):
        if model.graph.value_info[index].name in affected_values:
            del model.graph.value_info[index]

    inferred = onnx.shape_inference.infer_shapes(model, strict_mode=True)
    onnx.checker.check_model(inferred)
    types = value_types(inferred)
    nodes_by_name = {node.name: node for node in inferred.graph.node}

    for node_name, source_value, cast_value in patches:
        cast_node = nodes_by_name[f"Cast_{source_value}_trt10_int32"]
        if cast_node.op_type != "Cast" or list(cast_node.input) != [source_value]:
            raise ValueError(f"invalid Cast inserted after {node_name}")
        if types.get(cast_value) != TensorProto.INT32:
            raise ValueError(f"inferred type for {cast_value} is not INT32")
        remaining = [node.name for node in inferred.graph.node
                     if source_value in node.input and node.name != cast_node.name]
        if remaining:
            raise ValueError(
                f"unrewired consumers remain for {source_value}: {remaining}"
            )
    return inferred


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path,
                        help="source SuperPoint ONNX model")
    parser.add_argument("--output", required=True, type=Path,
                        help="new device-specific ONNX path; must not exist")
    return parser.parse_args()


def main():
    args = parse_args()
    source_path = args.input.resolve(strict=True)
    requested_output_path = args.output.absolute()
    if not source_path.is_file():
        raise SystemExit(f"input is not a regular file: {source_path}")
    if os.path.lexists(requested_output_path):
        raise SystemExit(
            f"output already exists; refusing to overwrite: {requested_output_path}"
        )
    output_path = requested_output_path.resolve()
    if output_path == source_path:
        raise SystemExit("input and output resolve to the same path; refusing to overwrite")
    if os.path.lexists(output_path):
        raise SystemExit(f"output already exists; refusing to overwrite: {output_path}")
    if not output_path.parent.is_dir():
        raise SystemExit(f"output directory does not exist: {output_path.parent}")

    source_bytes = source_path.read_bytes()
    model = onnx.load_model_from_string(source_bytes)
    onnx.checker.check_model(model)
    inferred_source = onnx.shape_inference.infer_shapes(model, strict_mode=True)
    onnx.checker.check_model(inferred_source)
    patches = validate_and_patch(model, inferred_source)
    verified = verify_patched_model(model, patches)
    output_bytes = verified.SerializeToString()

    # Exclusive creation prevents overwriting a file created after the preflight check.
    try:
        with output_path.open("xb") as output_file:
            output_file.write(output_bytes)
    except FileExistsError:
        raise SystemExit(f"output appeared during generation; refusing to overwrite: {output_path}")

    print(f"source: {source_path}")
    print(f"source_sha256: {sha256(source_bytes)}")
    for node_name, source_value, cast_value in patches:
        print(f"patch: {node_name} output {source_value} -> INT32 as {cast_value}")
    print(f"output: {output_path}")
    print(f"output_sha256: {sha256(output_bytes)}")
    print("validation: ONNX checker and strict shape inference passed")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, onnx.checker.ValidationError,
            onnx.shape_inference.InferenceError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise SystemExit(1) from exc
