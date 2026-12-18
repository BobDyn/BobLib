"""Experimental dependency trials for the recognized OpenModelica DAE layout.

Produces a conservative equation closure, never a numerically inferred sparsity.
Unrecognized evaluator layouts are rejected. Full residuals remain the acceptance
test. External functions must be deterministic for fixed inputs; validate each
new model against full evaluation before relying on this experimental path.
"""
import json
import re
from pathlib import Path


def storage_references(body):
    """Parse individual comments, including STATE(n), without crossing delimiters."""
    names = set()
    for comment in re.findall(r'/\*(.*?)\*/', body, re.S):
        match = re.fullmatch(r'(.+) [A-Za-z_]+(?:\(\d+\))?', comment.strip())
        if match:
            names.add(match[1])
    return names


def generate(directory):
    directory = Path(directory)
    setup = (directory / 'model.c').read_text()
    for field in ('nSamples', 'nStateSets', 'nDelayExpressions', 'nBaseClocks'):
        count = re.search(rf'data->modelData->{field} = (\d+);', setup)
        if count is None or int(count[1]):
            raise ValueError(f'Dependency trials do not support {field}')
    metadata = json.loads((directory / 'model_info.json').read_text())
    equations = {str(e['eqIndex']): e for e in metadata['equations']}
    source = (directory / 'model_16dae.c').read_text()
    main = source.split('int model_evaluateDAEResiduals', 1)[1].split(
        '/* initialize the daeMode variables */')[0]
    calls = re.findall(r'model_eqFunction_(\d+)\(data, threadData\);', main)
    blocks = re.findall(
        r'evalStages = ([0-9+]+);\s*'
        + re.escape('if ((evalStages & currentEvalStage) && !((currentEvalStage!=EVAL_DISCRETE)?(')
        + r'([01])' + re.escape('):0)) {')
        + r'\s*model_eqFunction_(\d+)\(data, threadData\);'
        + r'\s*threadData->lastEquationSolved = \3;\s*}', main)
    stages = [stage for stage, _, _ in blocks]
    if [call for _, _, call in blocks] != calls:
        raise ValueError('Unsupported DAE evaluation guards')
    if not calls or len(set(calls)) != len(calls) or len(stages) != len(calls):
        raise ValueError('Unsupported DAE evaluator layout')
    if any(8 not in map(int, stage.split('+')) for stage in stages):
        raise ValueError('Unsupported DAE evaluation stages')
    # A discrete-only guard is false during fixed-mode residual/Jacobian calls.
    calls = [call for _, skip, call in blocks if skip == '0']
    bodies = dict(re.findall(
        r'void model_eqFunction_(\d+)\(DATA \*data, threadData_t \*threadData\)\n\{(.*?)\n\}',
        '\n'.join(p.read_text() for p in directory.glob('model_16dae*.c')), re.S))
    nodes = []
    for call in calls:
        equation, body = equations[call], bodies[call]
        tag = equation.get('tag')
        definitions = equation.get('defines', [])
        always = tag == 'when'
        if tag == 'algorithm':
            expression = equation['equation']
            if len(expression) != 1:
                raise ValueError(f'Unsupported algorithm {call}')
            if expression[0].startswith('assert'):
                always = False  # Baseline checks assertions; rerun when any input changes.
            else:
                match = re.match(r'^\(([^()]*)\) := ', expression[0])
                if not match:
                    raise ValueError(f'Unsupported algorithm {call}')
                definitions = [v.strip() for v in match[1].split(',') if v.strip() != '_']
                references = storage_references(body)
                if any(not any(name == v or name.startswith((v+'[', v+'.'))
                               for name in references) for v in definitions):
                    raise ValueError(f'Unknown tuple outputs in {call}')
        elif tag not in ('assign', 'when'):
            raise ValueError(f'Unsupported equation tag {tag}')
        # Include all C storage comments, even output references: conservative
        # over-inclusion is safe and captures tuple functions' actual inputs.
        uses = set(equation.get('uses', []))
        uses.update(storage_references(body))
        if re.search(r'\bsolve_(?:linear|nonlinear|mixed)_system\s*\(', body):
            raise ValueError('Inner system solvers are unsupported')
        nodes.append({'id': int(call), 'uses': sorted(uses), 'defines': definitions,
                      'always': always})
    all_uses = {v for node in nodes for v in node['uses']}
    for node in nodes:
        node['defines'] = sorted(set(node['defines']) | {
            v for defined in node['defines'] for v in all_uses
            if v.startswith((defined + '[', defined + '.'))})
    header = ['/* Generated dependency trial dispatch. Preserve compiler order. */']
    header += [f'extern void model_eqFunction_{c}(DATA*, threadData_t*);' for c in calls]
    header += ['static void (*trial_equations[])(DATA*, threadData_t*) = {']
    header += [f'  model_eqFunction_{c},' for c in calls]
    header += ['};']
    # Conditional when assignments must start from frozen values, not the
    # baseline's potentially changed discrete outputs.
    reset_names = set()
    required_resets = {name for node in nodes
                       if equations[str(node['id'])].get('tag') == 'when'
                       for name in node['defines']}
    for kind in ('real', 'integer', 'boolean'):
        indices = set()
        for node in nodes:
            if equations[str(node['id'])].get('tag') != 'when':
                continue
            body = bodies[str(node['id'])]
            for name in node['defines']:
                pattern = (rf'{kind}VarsIndex\[(\d+)\]\] /\* '
                           + re.escape(name) + r' [A-Za-z_]+ \*/')
                found = re.findall(pattern, body)
                if found:
                    reset_names.add(name)
                    indices.update(map(int, found))
        header += [f'static const int trial_{kind}_resets[] = {{'
                   + ','.join(map(str, sorted(indices))) + (',' if indices else '') + '-1};']
    if reset_names != required_resets:
        raise ValueError(f'Unrecognized conditional storage: {sorted(required_resets-reset_names)}')
    (directory / 'dae_subset.h').write_text('\n'.join(header) + '\n')
    (directory / 'dae_dependencies.json').write_text(json.dumps(nodes) + '\n')
    return nodes


if __name__ == '__main__':
    import sys
    generate(sys.argv[1])
