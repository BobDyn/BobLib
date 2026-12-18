"""Remove generated temporary slices around fixed two-column calibration tables.

Values remain in the original mutable parameter storage. Interpolation and
endpoint extrapolation retain interpolateFixed's operation and search order.
"""
import re
from pathlib import Path

HELPER = r'''
static double bob_interpolate_table(threadData_t *threadData,const double *table,
    long count,long capacity,double query) {
  if(count<1 || count>capacity)
    throwStreamPrint(threadData,"Invalid fixed table point count");
  if(count==1) return table[1];
  long i=0;
  while(i<count-2 && query>=table[2*(i+1)]) i++;
  double x=table[2*i],next=table[2*(i+1)];
  if(!(next>x)) throwStreamPrint(threadData,"Interpolation breakpoints must increase");
  return table[2*i+1]+(table[2*(i+1)+1]-table[2*i+1])*(query-x)/(next-x);
}
'''


def transform(source):
    if 'bob_interpolate_table' in source:
        raise ValueError('Table specialization is already installed')
    count = 0
    def replace(match):
        nonlocal count
        body = match[2]
        if 'omc_BobLib_Utilities_Math_interpolateFixed(' not in body or 'index_alloc_real_array(' not in body:
            return match[0]
        tables = re.findall(r'realParameter\[(\d+)\].*?, 2, \(_index_t\)(\d+), \(_index_t\)2\);', body)
        points = re.findall(r'create_integer_array_from_range\([^\n]+integerParameter\[(\d+)\]', body)
        if len(tables)!=2 or tables[0]!=tables[1] or len(points)!=2 or points[0]!=points[1]:
            raise ValueError('Unsupported generated table slices')
        offset, capacity = tables[0]
        body, calls = re.subn(r'omc_BobLib_Utilities_Math_interpolateFixed\(threadData, tmp\d+, tmp\d+, ',
            f'bob_interpolate_table(threadData,data->simulationInfo->realParameter+{offset},'
            f'data->simulationInfo->integerParameter[{points[0]}],{capacity},', body)
        if calls!=1:
            raise ValueError('Expected one interpolation per equation')
        body = re.sub(r'^\s*(?:real_array|integer_array|index_spec_t|modelica_integer) tmp\d+;\n', '', body, flags=re.M)
        body = re.sub(r'^\s*(?:real_array_create|create_integer_array_from_range|create_index_spec|index_alloc_real_array)\([^\n]+\);\n', '', body, flags=re.M)
        body = re.sub(r'^\s*tmp\d+ = size_of_dimension_base_array\([^\n]+\);\n', '', body, flags=re.M)
        count += 1
        return match[1]+body+match[3]
    result = re.sub(r'(void \w+_eqFunction_\d+\(DATA \*data, threadData_t \*threadData\)\n\{)(.*?)(\n\})',
                    replace, source, flags=re.S)
    if count==0:
        raise ValueError('No supported table slices found')
    start = re.search(r'^void \w+_eqFunction_\d+\(', result, re.M).start()
    return result[:start]+HELPER+'\n'+result[start:], count


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    args=parser.parse_args()
    text,count=transform(args.source.read_text())
    args.source.write_text(text)
    print(f'Specialized {count} table interpolations')
