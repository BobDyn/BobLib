"""Specialize scalar FMU array indices, guarded against a different runtime layout."""
import argparse
import re
from pathlib import Path

MAPS = {
    'realVarsIndex': 'nVariablesRealArray', 'integerVarsIndex': 'nVariablesIntegerArray',
    'booleanVarsIndex': 'nVariablesBooleanArray', 'stringVarsIndex': 'nVariablesStringArray',
    'realParamsIndex': 'nParametersRealArray', 'integerParamsIndex': 'nParametersIntegerArray',
    'booleanParamsIndex': 'nParametersBooleanArray', 'stringParamsIndex': 'nParametersStringArray',
}


def transform(source):
    return re.sub(r'data->simulationInfo->(?:'+ '|'.join(MAPS) +r')\[(\d+)\]', r'\1', source)


def install(sources):
    runtime = sources/'simulation/arrayIndex.c'
    source = runtime.read_text()
    if 'BobLib scalar layout guard' in source:
        raise ValueError('Layout already specialized')
    start = source.index('void computeVarIndices(')
    end = source.index('\n}', start)
    guard = '\n  /* BobLib scalar layout guard. Values remain independently tunable. */\n'
    for index, count in MAPS.items():
        guard += f'''  for(size_t bob_i=0;bob_i<=modelData->{count};bob_i++)
    assertStreamPrint(NULL,simulationInfo->{index}[bob_i]==bob_i,
      "Specialized FMU requires a scalar identity layout: {index}");\n'''
    runtime.write_text(source[:end]+guard+source[end:])
    counts = {}
    for path in sources.glob('*.c'):
        original = path.read_text()
        updated = transform(original)
        if updated != original:
            counts[path.name] = original.count('data->simulationInfo->')-updated.count('data->simulationInfo->')
            path.write_text(updated)
    if not counts:
        raise ValueError('No generated scalar accesses found')
    return counts


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', type=Path)
    args = parser.parse_args()
    print(install(args.sources))
