"""Specialize generated accesses for the fixed 2-by-6 actuation polynomial rows.

The polynomial, operation order and calibration storage remain unchanged.
Only generic variadic array indexing is replaced with direct row-major indexing.
"""
import argparse
from pathlib import Path


def specialize(source):
    begin = source.index('modelica_real omc_PortActuation_evaluate(')
    end = source.index('modelica_metatype boxptr_PortActuation_evaluate(', begin)
    section = source[begin:end]
    for index in ('((modelica_integer) 6)', '_j'):
        expression = f'real_array_get(_coefficients, 3, _segment, _quantity, {index})'
        if section.count(expression) != 1:
            raise ValueError('Unexpected generated quintic accessor')
        offset = f'((_segment-1)*2+(_quantity-1))*6+({index}-1)'
        section = section.replace(expression, f'((modelica_real*)_coefficients.data)[{offset}]')
    marker = '  _tailrecursive: OMC_LABEL_UNUSED'
    if section.count(marker) != 1:
        raise ValueError('Unexpected generated function body')
    section = section.replace(marker, marker+'''
  if (_coefficients.ndims!=3 || _coefficients.dim_size[1]!=2 ||
      _coefficients.dim_size[2]!=6 || _quantity<1 || _quantity>2)
    throwStreamPrint(threadData, "Invalid actuation coefficient shape or quantity");''')
    return source[:begin]+section+source[end:]


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('functions', type=Path)
    args = parser.parse_args()
    args.functions.write_text(specialize(args.functions.read_text()))
