"""Replace the pinned backbone's decomposed channel normalization with ONNX LayerNormalization."""

import argparse
from collections import Counter
from pathlib import Path

import onnx
from onnx import helper, numpy_helper, version_converter


def fuse(source, target):
    model = version_converter.convert_version(onnx.load(source), 17)
    by_output = {output: node for node in model.graph.node for output in node.output}
    consumers = Counter(value for node in model.graph.node for value in node.input)
    display_outputs = {value.name for value in model.graph.output}
    used = set()
    replacements = {}
    for add in model.graph.node:
        if add.op_type != 'Add' or not add.name.endswith('/Add_1'):
            continue
        prefix = add.name.removesuffix('/Add_1')
        names = ('ReduceMean', 'Sub', 'Constant', 'Pow', 'ReduceMean_1', 'Constant_1',
                 'Add', 'Sqrt', 'Div', 'Mul')
        pattern = {node.name.rsplit('/', 1)[-1]: node for node in model.graph.node
                   if node.name.startswith(prefix + '/') and node.name.rsplit('/', 1)[-1] in names}
        if len(pattern) != len(names):
            continue
        sub, mul = pattern['Sub'], pattern['Mul']
        if add.input[0] != mul.output[0] or sub.input[1] != pattern['ReduceMean'].output[0]:
            raise ValueError(f'Unexpected normalization topology for {prefix}')
        axes = next(value.ints for value in pattern['ReduceMean'].attribute if value.name == 'axes')
        epsilon_node = by_output[pattern['Add'].input[1]]
        epsilon = float(numpy_helper.to_array(epsilon_node.attribute[0].t))
        outputs = {value for node in pattern.values() for value in node.output}
        external = consumers.copy()
        external.subtract(value for node in list(pattern.values()) + [add] for value in node.input)
        if outputs & display_outputs or any(external[value] for value in outputs):
            raise ValueError(f'Intermediate normalization tensor also used elsewhere for {prefix}')
        replacements[add.name] = helper.make_node(
            'LayerNormalization', [sub.input[0], mul.input[1], add.input[1]], list(add.output),
            name=prefix + '/LayerNormalization', axis=axes[0], epsilon=epsilon, stash_type=1)
        used.update(node.name for node in pattern.values())
    if len(replacements) != 17:
        raise ValueError(f'Expected 17 normalization blocks, found {len(replacements)}')
    nodes = [replacements.get(node.name, node) for node in model.graph.node if node.name not in used]
    del model.graph.node[:]
    model.graph.node.extend(nodes)
    onnx.checker.check_model(model)
    onnx.save(model, target)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('target', type=Path)
    args = parser.parse_args()
    fuse(args.source, args.target)
